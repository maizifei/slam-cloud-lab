"""Post-run verify every chosen seed against actual adapter output and the same
recorded source LIO, with causal epoch and observation-time bounds."""
import csv,json,sys
from pathlib import Path
import numpy as np
from feedback import ns,sha_line,mat,row_pose,interp,MAX_HF_AGE_NS,ACK_ACTIVE_NS
def audit(o):
    d=o/'run';rows=[json.loads(s) for s in (d/'producer.jsonl').read_text().splitlines()]
    hf={ns(s.split()[0]):s for s in (d/'hf_local.tum').read_text().splitlines()}
    lio={ns(s.split()[0]):mat(s.split()[1:]) for s in (d/'lio_local.tum').read_text().splitlines()}
    aa=(d/'map_prior_anchor.csv').read_text().splitlines();ar=list(csv.DictReader(aa))
    assert [x['event'] for x in ar]==['capture','received','bound'];anchor=row_pose(ar[-1]);ash=sha_line(aa[-1])
    decisions=(d/'map_prior_decisions.csv').read_text().splitlines();dr=list(csv.DictReader(decisions))
    ack={sha_line(s):x for s,x in zip(decisions[1:],dr) if x['event']=='submit'}
    pub={x['source_ns']:x for x in rows if x['reason']=='published'}
    binding=np.array(json.loads((o/'fixed-binding.json').read_text())['T_map_lio'])
    counts={};maxdiff=0.
    def check(A,B):
        nonlocal maxdiff
        z=float(np.max(abs(np.array(A)-np.array(B))));maxdiff=max(maxdiff,z);assert z<2e-6,z
    def tape(t):
        k=min((j for j in lio if abs(j-t)<=1000),key=lambda j:abs(j-t));return lio[k]
    for x in rows:
        if 'feedback_seed' not in x:continue # pending deadline before matching
        m=x['feedback_seed'];kind=m['seed_kind'];t=x['source_ns'];now=m['seed_select_mono_ns'];L=np.array(m['source_lio'])
        counts[kind]=counts.get(kind,0)+1;check(L,tape(t))
        assert now<=x['work_begin_ns']<=x['work_end_ns']<=x['decision_monotonic_ns']
        if kind=='hf_causal':
            u=m['hf_epoch_ns'];assert 0<=t-u<=MAX_HF_AGE_NS and m['lio_lo_ns']<=u<=m['lio_hi_ns']<=t
            assert max(m['hf_observed_mono_ns'],m['lio_lo_observed_ns'],m['lio_hi_observed_ns'],m['anchor_observed_mono_ns'])<=now
            assert u in hf and sha_line(hf[u])==m['hf_line_sha256'] and ash==m['anchor_sha256'] and m['anchor_state_ns']==ns(ar[-1]['state_s'])<=t
            H=mat(hf[u].split()[1:]);check(H,m['hf_pose']);check(anchor,m['T_map_hf_world'])
            L0,L1=np.array(m['lio_lo']),np.array(m['lio_hi']);check(L0,tape(m['lio_lo_ns']));check(L1,tape(m['lio_hi_ns']))
            Lu=interp(u,m['lio_lo_ns'],m['lio_hi_ns'],L0,L1);check(Lu,m['lio_at_hf'])
            T=anchor@H@np.linalg.inv(Lu)@L
        elif kind=='ack_causal':
            a=m['ack_ns'];r=ack[m['ack_line_sha256']];assert abs(ns(r['epoch'])-a)<=1000 and a<t and ns(r['process_state'])==m['ack_process_ns']<=t
            assert pub[a]['decision_monotonic_ns']<=m['ack_observed_mono_ns']<=now
            M=np.array(pub[a]['T_map_imu']);La=tape(a);check(M,m['ack_pose']);check(La,m['ack_lio'])
            if m['fallback_reason']=='ack_fresh':assert m['mode']=='ack-then-hf' and t-a<=ACK_ACTIVE_NS
            T=M@np.linalg.inv(La)@L
        else:assert kind=='fixed_bootstrap';T=binding@L
        check(T,x['seed_T_map_imu'])
    assert counts.get('hf_causal',0)>0 and sum(counts.values())==sum('geometry' in x for x in rows)
    report=dict(stage='Map-4I-feedback-audit',seed_counts=counts,max_matrix_reconstruction_error=maxdiff,feedback_from_live_same_process_export=True,
                adapter_acknowledged_map_only=True,causal_epoch_and_observation_times=True,no_reference=True,formal_accuracy=False,promotion=False)
    (o/'feedback-audit.json').write_text(json.dumps(report,indent=2)+'\n');print(report,flush=True);return report
if __name__=='__main__':audit(Path(sys.argv[1]))
