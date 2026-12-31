"""Reference-isolated D07 evaluation: direct timestamp interpolation, fixed one-time
anchor, common epochs, both nominal reference-body semantics. No pose exported.
This cannot establish formal accuracy while reference/IMU calibration is open.
"""
import bisect,csv,collections as C,json,sys
from decimal import Decimal
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation,Slerp
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4o'))
from normal_model import read,write,sha
from radius_eval import lines
NS=1_000_000_000
def ns(s):return int(Decimal(str(s))*NS)
def pose(v):
    a=np.asarray(v,float);assert a.shape==(7,) and np.isfinite(a).all() and abs(np.linalg.norm(a[3:])-1)<.002
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(a[3:]).as_matrix();T[:3,3]=a[:3];return T
class Series:
    def __init__(self,t,P):
        self.t=np.array(t,dtype=np.int64);self.P=np.array(P,float);assert len(self.t)==len(self.P)>2 and np.all(np.diff(self.t)>0)
    def at(self,t,maxgap=200_000_000,snap=1000):
        i=int(np.searchsorted(self.t,t));cand=[j for j in (i-1,i) if 0<=j<len(self.t)]
        j=min(cand,key=lambda j:abs(int(self.t[j])-t))
        if abs(int(self.t[j])-t)<=snap:return self.P[j],int(abs(int(self.t[j])-t))
        if i==0 or i==len(self.t):return None,None
        a,b=int(self.t[i-1]),int(self.t[i]);gap=b-a
        if gap>maxgap:return None,None
        v=(t-a)/gap;X=self.P[i-1];Y=self.P[i];T=np.eye(4)
        T[:3,3]=(1-v)*X[:3,3]+v*Y[:3,3];T[:3,:3]=Slerp([0,1],Rotation.from_matrix([X[:3,:3],Y[:3,:3]]))([v]).as_matrix()[0]
        return T,gap
def tum(path):
    a=[l.split() for l in path.open() if l.strip()];return Series([ns(x[0]) for x in a],[pose(x[1:]) for x in a])
def ref_series(reference,origin):
    d=list(csv.DictReader((reference/'circle_day_fwd_rev_02.csv').open()));assert len(d)==8221
    P=[pose([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in d]
    for T in P:T[:3,3]-=origin
    return Series([ns(x['timestamp']) for x in d],P)
def error(A,B):
    d=A[:3,3]-B[:3,3];return dict(position_m=float(np.linalg.norm(d)),horizontal_m=float(np.linalg.norm(d[:2])),vertical_abs_m=float(abs(d[2])),
      rotation_deg=float(np.degrees(Rotation.from_matrix(B[:3,:3].T@A[:3,:3]).magnitude())))
def stat(v):
    a=np.asarray(v,float);return dict(n=len(a),rms=float(np.sqrt(np.mean(a*a))),p50=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(max(a))) if len(a) else None
def agg(rr):
    return {k:stat([r[k] for r in rr]) for k in ('position_m','horizontal_m','vertical_abs_m','rotation_deg')}
def anchor(arm):
    a=list(csv.DictReader((arm/'run/map_prior_anchor.csv').open()));assert [r['event'] for r in a]==['capture','received','bound']
    W,R,B=[pose([float(r[k]) for k in ('tx','ty','tz','qx','qy','qz','qw')]) for r in a]
    assert np.max(abs(B@W-R))<1e-7
    return B,R
def score(H,control,candidate,asset,reference,native,out):
    h,a,b=[x/'arm' for x in (H,control,candidate)]
    Q=read(a/'bag-input.json');assert read(b/'bag-input.json')==Q and all(read(h/'input.json')[k]==Q[k] for k in ('/livox/imu','/lio/odom'))
    ro=read(a/'roster.json');assert ro==read(b/'roster.json') and len(ro)==727
    ap=read(a/'anchor-plan.json');assert ap==read(b/'anchor-plan.json')
    rep=read(asset/'map-report.json');assert rep['map_pcd_sha256']==ap['map_sha256']==sha(asset/'map.pcd')
    e=yaml.safe_load((native/'params.yaml').read_text())['/**']['ros__parameters']['lio.extrinsic.lidar_imu'];E=np.eye(4);E[:3,3]=e[:3];E[:3,:3]=np.array(e[3:]).reshape(3,3,order='F')
    S=ref_series(reference,np.asarray(rep['origin_in_nominal_map']));boot=ap['bootstrap_ns'];A=np.asarray(ap['source_bootstrap']['T_map_imu_at_bootstrap'])
    X={'LIO':tum(h/'run/lio_local.tum'),'H':tum(h/'run/hf_local.tum'),'M_control':tum(a/'run/hf_local.tum'),'M_candidate':tum(b/'run/hf_local.tum')}
    for x in (a,b):assert sha(x/'run/lio_local.tum')==sha(h/'run/lio_local.tum')
    B={}
    for k in ('LIO','H'):
        T,d=X[k].at(boot);assert T is not None;B[k]=A@np.linalg.inv(T)
    for k,x in [('M_control',a),('M_candidate',b)]:
        B[k],R=anchor(x);assert np.max(abs(R-A))<1e-7
    events={}
    for k,x in [('M_control',a),('M_candidate',b)]:
        raw=lines(x/'run/producer.jsonl');assert [r['source_ns'] for r in raw]==[r['source_ns'] for r in ro]
        events[k]={r['source_ns']:r for r in raw if r['reason']=='published'}
        assert len(events[k])==len((x/'run/map_prior_received_ns.txt').read_text().splitlines())
    rows=[];poses=[];exclude=C.Counter();refgaps=[]
    for r in ro:
        t=int(r['source_ns']);R,gap=S.at(t)
        if R is None:exclude['reference_unbracketed']+=1;continue
        v={k:x.at(t) for k,x in X.items()}
        if any(P is None for P,g in v.values()):exclude['trajectory_unbracketed']+=1;continue
        T={k:B[k]@P for k,(P,g) in v.items()};refs={'reference_as_imu':R,'reference_as_lidar':R@np.linalg.inv(E)}
        refgaps.append(gap);m={}
        for f,Y in refs.items():
            m[f]={k:error(Z,Y) for k,Z in T.items()}
            for k in events:
                if t in events[k]:
                    w=events[k][t];m[f][k+'_measurement']=error(np.asarray(w['T_map_imu']),Y)
        z=dict(source_ns=t,elapsed_from_boot_s=(t-boot)/NS,errors=m,
           control_has_map=t in events['M_control'],candidate_has_map=t in events['M_candidate'],
           candidate_extra=bool(t in events['M_candidate'] and events['M_candidate'][t]['geometry'].get('extra_attempted',False)))
        rows.append(z);poses.append((refs,T))
    assert len(rows)>=700
    t=[x['source_ns'] for x in rows];groups={};rpe={}
    for f in ('reference_as_imu','reference_as_lidar'):
        o={}
        for k in X:o[k]=agg([r['errors'][f][k] for r in rows])
        for name,cond,key in [('control_all',lambda r:r['control_has_map'],'M_control_measurement'),
                              ('candidate_original',lambda r:r['candidate_has_map'] and not r['candidate_extra'],'M_candidate_measurement'),
                              ('candidate_radius_extra',lambda r:r['candidate_extra'],'M_candidate_measurement'),
                              ('candidate_only',lambda r:r['candidate_has_map'] and not r['control_has_map'],'M_candidate_measurement')]:
            o[name]=agg([r['errors'][f][key] for r in rows if cond(r)])
        for name,cond in [('common_map',lambda r:r['control_has_map'] and r['candidate_has_map']),('candidate_only_map',lambda r:r['candidate_has_map'] and not r['control_has_map']),('neither_map',lambda r:not r['control_has_map'] and not r['candidate_has_map'])]:
            o[name]={k:agg([r['errors'][f][k] for r in rows if cond(r)]) for k in X}
        groups[f]=o;rpe[f]={}
        for seconds in (10,30,60):
            G={k:[] for k in X}
            for i,a0 in enumerate(t):
                goal=a0+seconds*NS;j=bisect.bisect_left(t,goal);cc=[q for q in (j-1,j) if i<q<len(t)]
                if not cc:continue
                j=min(cc,key=lambda q:abs(t[q]-goal))
                if abs(t[j]-goal)>200_000_000:continue
                R0,R1=poses[i][0][f],poses[j][0][f];refrel=np.linalg.inv(R0)@R1
                for k in X:G[k].append(error(np.linalg.inv(poses[i][1][k])@poses[j][1][k],refrel))
            rpe[f][str(seconds)]={k:agg(v) for k,v in G.items()}
    out.mkdir(parents=True,exist_ok=True)
    write(out/'report.json',dict(stage='Map-4Q-D07-nominal-reference-score',source_roster=727,common_epochs=len(rows),exclusions=dict(exclude),
       reference_bracket_gap_ms=stat([x/1e6 for x in refgaps]),groups=groups,relative_pose_error=rpe,
       direct_reference_interpolation_no_LIO_propagation=True,single_known_anchor_no_trajectory_fit=True,actual_M_anchor_binding=True,
       reference_both_nominal_body_hypotheses=True,reference_used_only_post_replay=True,formal_accuracy=False,reference_frame_crs_calibration_unqualified=True,promotion=False))
    with (out/'errors.jsonl').open('w') as f:
        for r in rows:f.write(json.dumps(r,allow_nan=False)+'\n')
    print(json.dumps({k:{j:v['position_m'] for j,v in z.items() if j in (*X,'control_all','candidate_original','candidate_radius_extra','candidate_only')} for k,z in groups.items()},indent=2))
if __name__=='__main__':score(*map(Path,sys.argv[1:]))
