"""One-time diagnostic reference seed extraction OR isolated oracle evaluation.
Never pass a reference trajectory to matcher/runtime. Oracle is nonadmitting.
"""
import bisect,csv,hashlib,json,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation,Slerp
U=Path(__file__).resolve().parent.parent
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def pose(v):
    a=np.asarray(v,float);assert a.shape==(7,) and np.isfinite(a).all() and abs(np.linalg.norm(a[3:])-1)<.002
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(a[3:]).as_matrix();T[:3,3]=a[:3];return T
def interp(lo,hi,t,a,b):
    assert lo<=t<=hi and hi-lo<=200_000_000
    if lo==hi:return a
    v=(t-lo)/(hi-lo);T=np.eye(4);T[:3,3]=(1-v)*a[:3,3]+v*b[:3,3]
    T[:3,:3]=Slerp([0,1],Rotation.from_matrix([a[:3,:3],b[:3,:3]]))([v]).as_matrix()[0];return T
class Evaluator:
    def __init__(self,native,hinput,asset,reference):
        self.native=native;self.asset=asset;self.m=read(asset/'map-report.json');self.r=read(native/'native-body-report.json')
        assert self.r['qualified_for_shadow'] and sha(asset/'map.pcd')==self.m['map_pcd_sha256']
        self.good=[x for x in read(native/'native-body-roster.json') if x['reason']=='qualified'];assert len(self.good)==821
        self.low=[json.loads(l) for l in (hinput/'lio-odom.jsonl').open()];self.lt=[x['stamp_ns'] for x in self.low];assert len(self.low)==8214
        self.refpath=reference/'circle_day_fwd_rev_02.csv'
        self.ref=list(csv.DictReader(self.refpath.open()));self.rt=np.array([float(x['timestamp']) for x in self.ref]);assert len(self.ref)==8221
        self.origin=np.asarray(self.m['origin_in_nominal_map']);self.lo=np.asarray(self.m['local_bounds_min']);self.hi=np.asarray(self.m['local_bounds_max'])
        prm=yaml.safe_load((native/'params.yaml').read_text())['/**']['ros__parameters'];ext=np.asarray(prm['lio.extrinsic.lidar_imu'],float)
        self.E=np.eye(4);self.E[:3,3]=ext[:3];self.E[:3,:3]=ext[3:].reshape(3,3,order='F')
    def at(self,d):return min(self.good,key=lambda x:abs(x['stamp_ns']-self.good[0]['stamp_ns']-int(d*1e9)))
    def hypotheses(self,r):
        t=r['source_scan_start_ns'];i=bisect.bisect_right(self.lt,t)-1;assert i>=0 and self.lt[i]<=t<=self.lt[i+1]<=r['stamp_ns']
        a,b=self.low[i:i+2];assert max(a['dispatch_bag_ns'],b['dispatch_bag_ns'])<=r['source_release_ns']
        L=interp(a['stamp_ns'],b['stamp_ns'],t,pose(a['pose']),pose(b['pose']))
        j=int(np.argmin(abs(self.rt-t*1e-9)));err=abs(float(self.rt[j])-t*1e-9);assert err<=2e-6
        v=[float(self.ref[j][k]) for k in ('x','y','z','qx','qy','qz','qw')];T=pose(v);T[:3,3]-=self.origin
        A=T@np.linalg.inv(L);B=T@np.linalg.inv(self.E)@np.linalg.inv(L);P=pose(r['raw_pose'])
        assert np.max(abs(P-pose(self.low[bisect.bisect_left(self.lt,r['stamp_ns'])]['pose'])))<1e-10
        return dict(source_ns=r['stamp_ns'],source_scan_start_ns=t,source_release_ns=r['source_release_ns'],scan_index=r['index'],body_sha256=r['native_body_sha256'],
           reference_row=j,reference_timestamp_s=float(self.rt[j]),association_error_s=err,reference_center_in_map_bbox=bool(np.all((T[:3,3]>=self.lo)&(T[:3,3]<=self.hi))),
           nominal_local_reference_pose=T.tolist(),lio_scan_start_bracket_ns=[a['stamp_ns'],b['stamp_ns']],
           hypotheses=[dict(frame='reference_as_imu',T_local_map_imu=(A@P).tolist()),dict(frame='reference_as_lidar',T_local_map_imu=(B@P).tolist())])
    def cloud(self,r):
        p=self.native/'native_trace'/f"body-{r['index']}.xyz";assert sha(p)==r['native_body_sha256']
        x=np.fromfile(p,dtype='<f4').reshape(-1,3).astype(float);assert len(x)==r['points'];return x
def seed(native,hinput,asset,reference,out):
    out.mkdir(parents=True,exist_ok=True);ev=Evaluator(native,hinput,asset,reference)
    # Fixed 90s from first qualified scan, selected after an exploratory local
    # oracle probe. Not independent initialization or a production benchmark.
    rr=ev.at(90);z=ev.hypotheses(rr)
    z.update(stage='Map-4L-D07-one-time-known-seed',dataset='D07',nominal_90s_probe_selected_after_exploration=True,reference_sha256=sha(ev.refpath),
      source_roster_sha256=sha(native/'native-body-roster.json'),map_sha256=ev.m['map_pcd_sha256'],origin_in_nominal_map=ev.origin.tolist(),one_reference_pose_only=True,
      nominal_pose_frame_not_certified=True,formal_accuracy=False,promotion=False)
    write(out/'seed.json',z);print(json.dumps(z,indent=2))
def oracle(native,hinput,asset,reference,out):
    import collections,time
    sys.path.insert(0,str(U/'map2e'));from guard import GuardModels,solve_guard
    from geometry import g,support
    out.mkdir(parents=True,exist_ok=True);ev=Evaluator(native,hinput,asset,reference);m=GuardModels(asset/'map.pcd')
    # Preregistered 10-second grid plus initial boundary probes. Each reference
    # pose is used only inside this isolated geometry oracle, never as runtime seed.
    times=sorted(set([4,30,45,60,90,120,180,300,600,800,*range(10,821,10)]));results=[];counts=collections.Counter()
    for d in times:
        r=ev.at(d);z=ev.hypotheses(r);x=ev.cloud(r);v=g.ds(x)
        for a in z['hypotheses']:
            S=np.array(a['T_local_map_imu']);v0=support(m.base,v,S);v1=support(m.model,v,S);T,stats=solve_guard(m,x,S);counts[(a['frame'],stats['reason'])]+=1
            results.append(dict(target_elapsed_s=d,source_ns=r['stamp_ns'],frame=a['frame'],center_inside_bbox=z['reference_center_in_map_bbox'],base_support=v0,guard_model_support=v1,geometry=stats))
    with (out/'oracle-diagnostics.jsonl').open('w') as f:
        for x in results:f.write(json.dumps(x,allow_nan=False)+'\n')
    G={}
    for name in ('reference_as_imu','reference_as_lidar'):
        for subset,rr in [('all',[z for z in results if z['frame']==name]),('inside',[z for z in results if z['frame']==name and z['center_inside_bbox']]),('outside',[z for z in results if z['frame']==name and not z['center_inside_bbox']])]:
            if rr:G[name+'_'+subset]=dict(n=len(rr),dispositions=dict(collections.Counter(z['geometry']['reason'] for z in rr)),
              near_fraction_median=float(np.median([z['guard_model_support']['near_fraction'] for z in rr])),
              plane_fraction_median=float(np.median([z['guard_model_support']['plane_fraction'] for z in rr])))
    rep=dict(stage='Map-4L-D07-geometry-oracle',dataset='D07',map_sha256=ev.m['map_pcd_sha256'],model=m.stats(),probe_epochs=len(times),groups=G,
      per_epoch_reference_used_only_in_isolated_evaluation=True,measurement_poses_not_exported=True,gnss=False,hf_factor_admission=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',rep);print(json.dumps(rep,indent=2))
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'seed':seed,'oracle':oracle}[mode](*map(Path,a))
