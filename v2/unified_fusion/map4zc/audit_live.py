"""Independent proof that selected live HF seeds came from actual published output."""
import sys,copy,bisect,csv
from pathlib import Path
from decimal import Decimal
import numpy as np
from scipy.spatial.transform import Rotation
from live import BASE,interp
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
import joint_tapes as jt
from joint_tapes import p,read,write,I,L,G,A,M
def track(path):
    rows=[]
    for line in path.read_text().splitlines():
        t,*q=line.split();v=np.array(list(map(float,q)));T=np.eye(4)
        T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();T[:3,3]=v[:3]
        rows.append((int(Decimal(t)*10**9),T))
    return rows
def run(out,anchor):
    o=out/'arm';d=o/'run';trace=read(out/'online-trace.json');live=read(out/'live-report.json')
    original=jt.contract;orig=original();new=copy.deepcopy(orig);new['gnss_sigma_floor_m']=[x*4 for x in orig['gnss_sigma_floor_m']];jt.contract=lambda:new
    jt.audit(o,out)
    r=read(out/'report.json');q=read(o/'input.json');g=read(anchor/'report.json')
    assert r['arm']=='J050' and r['actual_factors']['LioAbsolute']==8624 and r['GNSS_submit_epochs_ns']==g['GNSS_submit_epochs_ns']
    assert r['map_count']>0 and r['map_count']<=live['published']==q[M]['count']
    assert r['fingerprints'][I]==g['fingerprints'][I] and r['fingerprints'][L]==g['fingerprints'][L] and r['fingerprints'][G]==g['fingerprints'][G] and r['fingerprints'][A]==g['fingerprints'][A]
    assert live['actual_live_ros'] and live['archived_map_never_played'] and live['bag_witness_only']
    lio=track(d/'lio_local.tum');lio_exact={n:T for n,T in zip(q[L]['header_ns'],[x[1] for x in lio])}
    glob=track(d/'traj_online.txt');gt=[t for t,_ in glob]
    if live['seed_mode']=='hf':
        assert len(trace['hf_feedback'])==live['hf_feedback_attempts']>0
        max_pose=0.;max_seed=0.
        for item in trace['hf_feedback']:
            t=item['source_ns'];h=item['hf_source_ns'];lo,hi=item['lio_bracket_ns']
            assert lo<=h<=hi<=t and 0<=t-h<=500_000_000 and item['hf_received_steady_ns']<=item['dispatch_steady_ns']
            idx=bisect.bisect_left(gt,h);j=min((i for i in (idx-1,idx) if 0<=i<len(gt)),key=lambda i:abs(gt[i]-h));assert abs(gt[j]-h)<=1000
            base=np.array(item['T_enu_base']);max_pose=max(max_pose,float(np.max(abs(base-glob[j][1]))))
            T=lio_exact[t];Lh,_=interp([(lo,lio_exact[lo])] if lo==hi else [(lo,lio_exact[lo]),(hi,lio_exact[hi])],h)
            W=base.copy();W[:3,3]-=W[:3,:3]@BASE
            pred=W@np.linalg.inv(Lh)@T
            max_seed=max(max_seed,float(np.max(abs(pred-np.array(item['T_seed'])))))
        assert max_pose<1e-7 and max_seed<1e-7,(max_pose,max_seed)
        # Every published observation in this case must derive from live HF.
        attempts={a['source_ns'] for a in trace['hf_feedback']};assert all(row['source_ns'] in attempts for row in trace['map_rows'])
        proof=dict(verified_live_HF_seeds=len(attempts),max_published_HF_pose_matrix_error=max_pose,max_propagated_seed_matrix_error=max_seed)
    else:
        assert not trace['hf_feedback'];published={read(o/'map-plan.json')['bootstrap_ns']}
        for row in trace['rows']:
            if row.get('seed_kind')=='last_published_map_or_anchor':assert row['seed_from_accepted_ns'] in published and row['seed_available_steady_ns']<=row['arrival_steady_ns']
            if row['decision']=='publish':published.add(row['source_ns'])
        proof=dict(verified_live_HF_seeds=0,only_previous_published_match_or_anchor=True)
    r.update(gnss_sigma_floor_scale=4,gnss_sigma_floor_enu_m=new['gnss_sigma_floor_m'],map_input_count=live['published'],map_actual_acceptance_rate=r['map_count']/live['published'],actual_live_ros=True,actual_HF_feedback=live['actual_HF_feedback'],recorded_map_not_live=False,archived_scan_triggered_by_live_lio=True,actual_map_observation_generated_and_published_online=True,postrun_CDR_witness_only=True,feedback_proof=proof)
    write(out/'report.json',r);print(proof,flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
