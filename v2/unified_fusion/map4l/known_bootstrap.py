"""One known-seed geometry bootstrap. Reference trajectory is absent from this job."""
import collections,json,sys
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map2e'));from guard import GuardModels,solve_guard
from candidate import split,delta
from seed_geometry import read,write,sha,pose
def data(native,asset):
    r=read(native/'native-body-report.json');a=read(asset/'map-report.json')
    assert r['qualified_for_shadow'] and sha(asset/'map.pcd')==a['map_pcd_sha256']
    ro=read(native/'native-body-roster.json');good=[x for x in ro if x['reason']=='qualified'];assert len(good)==r['qualified']
    return a,ro,good
def cloud(native,r):
    p=native/'native_trace'/f"body-{r['index']}.xyz";assert sha(p)==r['native_body_sha256']
    x=np.fromfile(p,dtype='<f4').reshape(-1,3).astype(float);assert len(x)==r['points'];return x
def main(native,asset,seed_dir,out):
    out.mkdir(parents=True,exist_ok=True);a,ro,good=data(native,asset);s=read(seed_dir/'seed.json')
    assert s['source_roster_sha256']==sha(native/'native-body-roster.json') and s['origin_in_nominal_map']==a['origin_in_nominal_map'] and s['map_sha256']==a['map_pcd_sha256']
    i=next(i for i,v in enumerate(good) if v['index']==s['scan_index']);r=good[i];assert r['stamp_ns']==s['source_ns'] and r['native_body_sha256']==s['body_sha256']
    model=GuardModels(asset/'map.pcd');P=pose(r['raw_pose']);rows=[];hits=[]
    for p in s['hypotheses']:
        S=np.array(p['T_local_map_imu']);T,g=solve_guard(model,cloud(native,r),S);z=dict(frame=p['frame'],geometry=g)
        if T is not None:
            K=model.base if g['route']=='K12' else model.model;ck=split(K,cloud(native,r),S);z['split']=ck
            if ck['passed']:
                A=T@np.linalg.inv(P);checks=[];hits2=[]
                for v in good[i+1:i+4]:
                    W,g2=solve_guard(model,cloud(native,v),A@pose(v['raw_pose']))
                    checks.append(dict(source_ns=v['stamp_ns'],source_release_ns=v['source_release_ns'],body_sha256=v['native_body_sha256'],geometry=g2))
                    if W is not None:hits2.append((W,v))
                z['temporal_checks']=checks
                if len(hits2)==3:
                    W,v=hits2[-1];hits.append((W,v,p['frame'],checks))
        rows.append(z)
    ok=bool(len(hits)==len(s["hypotheses"])==2 and all(delta(x[0],y[0])['position_m']<=.3 and delta(x[0],y[0])['rotation_deg']<=5 for i,x in enumerate(hits) for y in hits[i+1:]))
    report=dict(stage='Map-4L-D07-known-bootstrap',dataset='D07',bootstrap_qualified=ok,seed_sha256=sha(seed_dir/'seed.json'),source_roster_sha256=sha(native/'native-body-roster.json'),map_sha256=a['map_pcd_sha256'],
      seed_from_single_reference_pose=True,reference_trajectory_absent=True,diagnostic_privileged_initialization=True,model=model.stats(),checks=rows,
      no_query_trajectory_fit=True,gnss=False,formal_accuracy=False,promotion=False)
    if ok:
        W,v,frame,checks=hits[0];A=W@np.linalg.inv(pose(v['raw_pose']))
        report['anchor']=dict(bootstrap_ns=v['stamp_ns'],earliest_approval_delivery_ns=max(x['source_release_ns'] for x in checks),
           T_map_imu_at_bootstrap=W.tolist(),T_map_lio=A.tolist(),validation_ids=['native:'+str(x['source_ns'])+':'+x['body_sha256'] for x in checks],
           anchor_body_sha256=v['native_body_sha256'],frame_hypothesis=frame,compatible_hypothesis_count=len(hits))
    write(out/'report.json',report);print(json.dumps(report,indent=2))
    # Admission job exports only the single geometry-validated anchor and its receipts.
    if ok:write(out/'anchor.json',report['anchor'])
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
