"""Reaudit the byte-exact feedback arms and the negative density evidence."""
import sys
from pathlib import Path
from normal_model import read,write,sha,U
sys.path.insert(0,str(U/'map4m'))
from mechanism import map_run,tape
sys.path.insert(0,str(U/'map4n'))
from density_summary import main as density
def main(root,out):
    out.mkdir(parents=True,exist_ok=True)
    density(root,out/'density-recomputed')
    D=read(out/'density-recomputed/report.json')
    assert D==read(root/'density-summary/report.json') and D['next_diagnostic_candidate'] is None
    shared=root/'shared';z=read(shared/'M-SHARED.json')
    assert z['files']=={x.relative_to(shared).as_posix():sha(x) for x in shared.rglob('*') if x.is_file() and x.name!='M-SHARED.json'}
    q=tape.fingerprint(tape.rows(shared/'bag'));assert q==read(shared/'bag-input.json') and tape.compact(q)==z['topics']
    P=read(root/'feedback-pair/report.json');assert P['strict_gate_both'] and P['same_all_topic_CDR_current_arms'] and P['no_policy_promotion']
    A={}
    for name,n in [('ack-then-hf',275),('hf-always',279)]:
        arm=root/name/'arm';assert read(arm/'bag-input.json')==q and sha(arm/'M-SHARED.json')==sha(shared/'M-SHARED.json')
        assert read(arm/'feedback-mode.json')['mode']==name
        r,ab=map_run(arm,out/name)
        p=P['arms'][name]
        assert r['map_factors']==n==p['map_factors'] and r['gnss_absent'] and p['pair']['GNSS_factors']==0
        assert r['lio_buffered']==p['pair']['M_lio_buffered']==p['pair']['H_lio_buffered']==8212
        assert r['max_edge_inclusive_map_outage_s']==p['outage_s'] and r['geometry_dispositions']==p['quality']
        A[name]=dict(map_factors=n,coverage=r['graph_coverage'],outage_s=r['max_edge_inclusive_map_outage_s'],
          compute_p95_ms=r['compute_ms']['p95'],pair=p['pair'],strict_gate=p['strict_gate'])
    write(out/'report.json',dict(stage='Map-4O-Map4N-closeout',density_negative_reproduced=True,byte_exact_shared_M=True,
      actual_M_accounting_reaudited=True,archived_HM_pair_verified=True,arms=A,old_ack_repeatability=P['old_ack_repeatability'],
      ack_vs_hf=P['ack_vs_hf'],prior_all_topic_CDR_equal=z['prior_all_topic_CDR_equal'],
      retained_map='v10',retained_diagnostic_feedback='ack-then-hf',formal_accuracy=False,promotion=False))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
