"""Offline source-time causal dual-output diagnostic; NEVER writes graph input.
No arrival-time, online implementation, trajectory truth, or accuracy claim.
"""
import json,sys
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
H=Path(__file__).resolve().parent
PLAN=json.loads((H.parent/'map1c3b3/LOCAL_PLAN.json').read_text())
PROFILES={'slow':(.2,5.),'fast':(.5,10.)}
def load(path):
    s=[x.split() for x in path.read_text().splitlines() if x.strip() and not x.startswith('#')]
    t=np.array([int(Decimal(x[0])*10**9) for x in s],np.int64)
    x=np.array([list(map(float,z[1:])) for z in s]);assert x.shape==(len(t),7) and np.isfinite(x).all() and np.all(np.diff(t)>0)
    return t,x[:,:3],R.from_quat(x[:,3:]).as_matrix()
def limit(v,m):
    n=np.linalg.norm(v);return v*min(1.,m/max(n,1e-15))
def derived(t,p,r,lt,lp,lr,vel,ang):
    outp=[];outr=[];ages=[];cs=[];rs=[];lstep=[]
    last=None
    for i,ti in enumerate(t):
        j=int(np.searchsorted(lt,ti,side='right'))-1
        assert j>=1 and lt[j]<=ti
        age=(ti-lt[j])/1e9;h=min(age,.15);dd=(lt[j]-lt[j-1])/1e9;assert dd>0
        # Only extrapolate from the last two causal LIO poses; cap horizon.
        l=lp[j]+(lp[j]-lp[j-1])*h/dd
        q=lr[j]@R.from_rotvec(R.from_matrix(lr[j-1].T@lr[j]).as_rotvec()*h/dd).as_matrix()
        ages.append(age)
        if last is None:y,z=p[i].copy(),r[i].copy()
        else:
            dt=(ti-t[i-1])/1e9;assert 0<dt<.2
            # Propagate SE(3) from previous smooth pose using local LIO increment.
            pred=y+z@(last[1].T@(l-last[0]));predr=z@last[1].T@q
            dv=limit(p[i]-pred,vel*dt);dw=limit(R.from_matrix(predr.T@r[i]).as_rotvec(),np.radians(ang)*dt)
            y=pred+dv;z=predr@R.from_rotvec(dw).as_matrix()
            cs.append(np.linalg.norm(dv)/dt);rs.append(np.degrees(np.linalg.norm(dw))/dt);lstep.append(np.linalg.norm(l-last[0]))
        outp.append(y.copy());outr.append(z.copy());last=(l,q)
    assert max(cs)<=vel+1e-9 and max(rs)<=ang+1e-9
    return np.array(outp),np.array(outr),dict(max_lio_source_age_s=max(ages),max_translation_correction_m_s=max(cs),
        max_rotation_correction_deg_s=max(rs),max_causal_lio_propagation_step_m=max(lstep),extrapolation_horizon_s=.15)
def stats(v):
    v=np.asarray(v);assert len(v)>0
    return dict(n=len(v),rms=float(np.sqrt(np.mean(v*v))),p95=float(np.quantile(v,.95)),max=float(v.max()))
def steps(p,r):
    return np.linalg.norm(np.diff(p,axis=0),axis=1),np.degrees(R.from_matrix(r[:-1].transpose(0,2,1)@r[1:]).magnitude())
def run(arm,out,case):
    report=json.loads((arm/'JOINT-report.json').read_text())
    W=np.array(report['T_map_world']);assert W.shape==(4,4)
    t,p,r=load(arm/'run/hf_local.tum');lt,lp,lr=load(arm/'run/lio_local.tum')
    mask=(t>=PLAN['approval_ns'])&(t>=lt[1]);t,p,r=t[mask],p[mask],r[mask];assert len(t)>10000
    p=p@W[:3,:3].T+W[:3,3];r=W[:3,:3]@r
    gap=PLAN['largest_fixed_gap'];b=gap['source_ns'];windows={'all':np.ones(len(t)-1,bool),'gap':(t[1:]>=gap['previous_source_ns'])&(t[1:]<b),'recovery_5s':(t[1:]>=b)&(t[1:]<=b+5*10**9),'recovery_30s':(t[1:]>=b)&(t[1:]<=b+30*10**9)}
    a,c=steps(p,r)
    out.mkdir(parents=True,exist_ok=True)
    res=dict(stage='Map-3-E3-offline-causal-output',case=case,source_time_only=True,raw_graph_unchanged=True,online_qualified=False,
        continuous_truth=False,formal_accuracy_admission=False,original_map_count_screen_pass=report.get('original_map_count_screen_pass'),
        actual_graph_factors=report['actual_graph_factors'],samples=len(t),first_output_ns=int(t[0]),raw={k:dict(step_m=stats(a[m]),step_deg=stats(c[m]))for k,m in windows.items()},profiles={},promotion=False)
    for name,(v,w) in PROFILES.items():
        y,z,diag=derived(t,p,r,lt,lp,lr,v,w)
        # Prefix must be byte identical even with all subsequent LIO records removed.
        n=800;limit_idx=np.searchsorted(lt,t[n-1],side='right')
        yy,zz,_=derived(t[:n],p[:n],r[:n],lt[:limit_idx],lp[:limit_idx],lr[:limit_idx],v,w)
        assert np.array_equal(yy,y[:n]) and np.array_equal(zz,z[:n])
        aa,cc=steps(y,z);ep=np.linalg.norm(y-p,axis=1);er=np.degrees(R.from_matrix(r.transpose(0,2,1)@z).magnitude())
        at={}
        for sec in (0,1,5,10,30,60):
            i=min(np.searchsorted(t,b+sec*10**9),len(t)-1);at[str(sec)]=dict(position_m=float(ep[i]),rotation_deg=float(er[i]),actual_s=float((t[i]-b)/1e9))
        res['profiles'][name]=dict(translation_cap_m_s=v,rotation_cap_deg_s=w,diagnostics=diag,causal_prefix_test=True,
            windows={k:dict(step_m=stats(aa[m]),step_deg=stats(cc[m]),raw_pose_difference_m=stats(ep[1:][m]),raw_pose_difference_deg=stats(er[1:][m]))for k,m in windows.items()},raw_pose_difference_after_recovery=at)
        with (out/(name+'-smooth-map-imu.tum')).open('w') as f:
            for ti,row in zip(t,np.c_[y,R.from_matrix(z).as_quat()]):
                f.write(f'{ti//10**9}.{ti%10**9:09d} '+' '.join(f'{x:.9f}' for x in row)+'\n')
    (out/'report.json').write_text(json.dumps(res,indent=2,allow_nan=False)+'\n')
    print(json.dumps(res,indent=2),flush=True)
if __name__=='__main__':run(Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3])
