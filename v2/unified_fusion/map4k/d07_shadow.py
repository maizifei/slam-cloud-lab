"""Independent offline geometry admission with source-only initial pose hypotheses.
No query reference or GNSS; no map measurement emitted to HF. Reject ambiguity."""
import collections,hashlib,json,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4c'))
from match import GuardModels,solve_guard
sys.path.insert(0,str(U/'map2d'))
from candidate import split,delta
from d07_body_audit import read,write,sha
def pose(v):
    v=np.asarray(v,float);assert v.shape==(7,) and np.isfinite(v).all() and .98<np.linalg.norm(v[3:])<1.02
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();T[:3,3]=v[:3];return T
def main(native,asset,out):
    out.mkdir(parents=True,exist_ok=True);r=read(native/'native-body-report.json');m=read(asset/'map-report.json')
    assert r['qualified_for_shadow'] and m['no_query_reference'] and m['no_query_sensor_data']
    assert sha(asset/'map.pcd')==m['map_pcd_sha256'] and sha(asset/'map-source-seeds.json')==m['seed_roster_sha256']
    rows=read(native/'native-body-roster.json');good=[x for x in rows if x['reason']=='qualified']
    assert len(good)==r['qualified'] and len(good)>=20
    def load(x):
        p=native/'native_trace'/f"body-{x['index']}.xyz";assert sha(p)==x['native_body_sha256']
        pts=np.fromfile(p,dtype='<f4').reshape(-1,3).astype(float);assert len(pts)==x['points'];return pts
    prm=yaml.safe_load((native/'params.yaml').read_text())['/**']['ros__parameters'];ext=np.asarray(prm['lio.extrinsic.lidar_imu'],float)
    E=np.eye(4);E[:3,3]=ext[:3];E[:3,:3]=ext[3:].reshape(3,3,order='F')
    # Only map-source trajectory pose convention hypotheses; both retained
    # separately. Opposite tangent direction may be needed on reverse starts.
    seeds=[]
    for x in read(asset/'map-source-seeds.json'):
        Q=pose(x['pose_xyzw'])
        for yaw in (0.,180.):
            rot=np.eye(4);rot[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix()
            for conv,T in [('map_from_imu',Q@rot),('map_from_lidar',Q@rot@np.linalg.inv(E))]:
                seeds.append((dict(source_row=x['source_row'],map_source_elapsed_s=x['elapsed_s'],yaw_hypothesis_deg=yaw,source_pose_hypothesis=conv),T))
    models=GuardModels(asset/'map.pcd');counts=collections.Counter();boot_trace=[];approved=None;start=good[0]['stamp_ns']
    candidates=[i for i,x in enumerate(good[:-3]) if 4e9<=x['stamp_ns']-start<=10e9]
    # fixed start-vicinity only; no per-frame alignment to reference. At most
    # seven initial candidates, stop after a uniquely validated solution.
    for i in candidates:
        x=good[i];P=pose(x['raw_pose']);cloud=load(x);hits=[]
        for sid,S in seeds:
            T,g=solve_guard(models,cloud,S);counts[g['reason']]+=1;z=dict(source_ns=x['stamp_ns'],seed=sid,geometry=g)
            if T is not None:
                model=models.base if g['route']=='K12' else models.model;check=split(model,cloud,S)
                z['split']=check
                if check['passed']:
                    A=T@np.linalg.inv(P);passed=[];checks=[]
                    for v in good[i+1:i+4]:
                        L=pose(v['raw_pose']);pred=A@L
                        W,g2=solve_guard(models,load(v),pred)
                        checks.append(dict(source_ns=v['stamp_ns'],geometry=g2))
                        if W is not None:passed.append(v['stamp_ns'])
                    z.update(validated_epochs=passed,validation=checks)
                    if len(passed)>=2:
                        hits.append((T,A,sid,passed));z['temporal_pass']=True
            boot_trace.append(z)
        # Do not choose among incompatible solutions by a score. One cluster
        # only, all pairwise pose differences within the fixed tolerance.
        if hits and all(delta(a[0],b[0])['position_m']<=.3 and delta(a[0],b[0])['rotation_deg']<=5. for j,a in enumerate(hits) for b in hits[j+1:]):
            T,A,sid,valid=hits[0];v=good[i+3]
            approved=dict(source_ns=x['stamp_ns'],approval_ns=v['stamp_ns'],approval_release_ns=v['source_release_ns'],seed=sid,validated_epochs=valid,cluster_size=len(hits),T_local_map_lio=A.tolist(),T_local_map_imu=T.tolist())
            break
        if hits:counts['ambiguous_bootstrap_cluster']+=1
    with (out/'bootstrap.jsonl').open('w') as f:
        for z in boot_trace:f.write(json.dumps(z,allow_nan=False)+'\n')
    result=dict(stage='Map-4K-D07-shadow',dataset='D07',source_roster_sha256=sha(native/'native-body-roster.json'),map_sha256=m['map_pcd_sha256'],model=models.stats(),
        qualified_native_scans=len(good),initial_hypotheses_per_scan=len(seeds),bootstrap_attempts=len(boot_trace),bootstrap_dispositions=dict(counts),bootstrap=approved,
        seed_from_map_session_only=True,map_source_pose_frame_not_certified=True,no_query_reference=True,gnss=False,hf_factor_admission=False,formal_accuracy=False,promotion=False)
    trace=[];accepted=[];dis=collections.Counter();times=[]
    if approved:
        A=np.array(approved['T_local_map_lio'])
        for x in rows:
            t=x['stamp_ns'];z=dict(source_ns=t,reason=x['reason'])
            if t<=approved['approval_ns'] or x.get('source_release_ns',0)<approved['approval_release_ns']:z['reason']='before_approval_or_unavailable'
            elif x['reason']=='qualified':
                T0=A@pose(x['raw_pose']);beg=time.monotonic();T,g=solve_guard(models,load(x),T0);dt=(time.monotonic()-beg)*1000;times.append(dt)
                z.update(reason=g['reason'],geometry=g,compute_ms=dt,seed_T_local_map_imu=T0.tolist(),source_release_ns=x['source_release_ns'],body_sha256=x['native_body_sha256'])
                if T is not None:z['T_local_map_imu']=T.tolist();accepted.append(t)
            dis[z['reason']]+=1;trace.append(z)
    with (out/'matching.jsonl').open('w') as f:
        for z in trace:f.write(json.dumps(z,allow_nan=False)+'\n')
    result.update(bootstrap_qualified=approved is not None,shadow_attempted=len(times),shadow_accepted=len(accepted),shadow_dispositions=dict(dis),shadow_compute_ms_p95=float(np.percentile(times,95)) if times else None,
        shadow_candidate_coverage=len(accepted)/len(times) if times else None,first_accepted_ns=accepted[0] if accepted else None,last_accepted_ns=accepted[-1] if accepted else None,
        longest_edge_inclusive_outage_s=float(max(np.diff([approved['approval_ns'],*accepted,rows[-1]['stamp_ns']]))/1e9) if approved else None,
        offline_only=True,ready_for_live_factor_review=bool(approved and len(accepted)>=10 and len(accepted)>=.75*len(times)))
    write(out/'report.json',result);print(json.dumps(result,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
