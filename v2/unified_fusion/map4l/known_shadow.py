"""Fixed anchored diagnostic shadow; no query trajectory, no HF factor output."""
import collections,json,sys,time
from pathlib import Path
import numpy as np
from known_bootstrap import data,cloud,read,write,sha,pose,GuardModels,solve_guard
def main(native,asset,boot,out):
    out.mkdir(parents=True,exist_ok=True);a,ro,good=data(native,asset);r=read(boot/'report.json')
    assert r['bootstrap_qualified'] and r['map_sha256']==a['map_pcd_sha256'] and r['source_roster_sha256']==sha(native/'native-body-roster.json')
    b=read(boot/'anchor.json');assert b==r['anchor'];A=np.array(b['T_map_lio']);m=GuardModels(asset/'map.pcd')
    stats=collections.Counter();accepted=[];times=[]
    with (out/'matching.jsonl').open('w') as f:
        for x in ro:
            t=x['stamp_ns'];reason=x['reason'];v=dict(source_ns=t)
            if t<=b['bootstrap_ns'] or x.get('source_release_ns',0)<=b['earliest_approval_delivery_ns']:reason='before_approval'
            elif reason=='qualified':
                P=A@pose(x['raw_pose']);start=time.monotonic();T,g=solve_guard(m,cloud(native,x),P);dt=(time.monotonic()-start)*1000;times.append(dt)
                reason=g['reason'];v.update(geometry=g,compute_ms=dt,source_release_ns=x['source_release_ns'],body_sha256=x['native_body_sha256'])
                if T is not None:accepted.append(t);v['T_map_imu']=T.tolist()
            v['reason']=reason;stats[reason]+=1;f.write(json.dumps(v,allow_nan=False)+'\n')
    report=dict(stage='Map-4L-D07-known-shadow',dataset='D07',attempted=len(times),accepted=len(accepted),dispositions=dict(stats),coverage=len(accepted)/len(times) if times else None,
      first_accepted_ns=accepted[0] if accepted else None,last_accepted_ns=accepted[-1] if accepted else None,longest_edge_inclusive_outage_s=float(max(np.diff([b['bootstrap_ns'],*accepted,ro[-1]['stamp_ns']]))/1e9),
      compute_p95_ms=float(np.percentile(times,95)) if times else None,reference_trajectory_absent=True,one_time_reference_derived_prior=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
