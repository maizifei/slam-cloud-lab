"""Offline source-time impulse rejection on translation ONLY; raw HF orientation unchanged.
Never alters raw HF, graph, global anchor or ROS2 output. Not true error/online acceptance.
"""
import json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map3e'))
from recovery_output import load,stats,steps,limit,PLAN
THRESHOLD_M=.20
HORIZON_S=.15
CAPS={'slow':.25,'fast':.50}
def filtered(t,p,r,lt,lp,lr,cap):
    y=p.copy();offset=np.zeros(3);last=None;trigger=[];age=[];rates=[];stale=0
    for i,ti in enumerate(t):
        j=int(np.searchsorted(lt,ti,side='right'))-1
        assert j>=1 and lt[j]<=ti
        lag=(ti-lt[j])/1e9;age.append(lag)
        # LIO translation extrapolation uses exclusively the last two prior
        # source epochs. No current/future HF increment is used to predict it.
        dt_l=(lt[j]-lt[j-1])/1e9;assert dt_l>0
        valid=lag<=HORIZON_S and dt_l<=.2
        l=lp[j]+(lp[j]-lp[j-1])*min(lag,HORIZON_S)/dt_l
        # Same pose-time LIO rotation for the previous local-to-global mapping.
        from scipy.spatial.transform import Rotation as R
        q=lr[j]@R.from_rotvec(R.from_matrix(lr[j-1].T@lr[j]).as_rotvec()*min(lag,HORIZON_S)/dt_l).as_matrix()
        if i:
            dt=(ti-t[i-1])/1e9;assert 0<dt<.2
            if valid and last[2]:
                motion=r[i-1]@last[1].T@(l-last[0])
                innovation=(p[i]-p[i-1])-motion
                if np.linalg.norm(innovation)>THRESHOLD_M:
                    offset-=innovation
                    trigger.append(dict(source_ns=int(ti),innovation_m=float(np.linalg.norm(innovation)),raw_step_m=float(np.linalg.norm(p[i]-p[i-1])),lio_prediction_m=float(np.linalg.norm(motion))))
            else:stale+=1 # no invented motion: raw increment with bounded residual unwind
            correction=limit(-offset,cap*dt);offset+=correction
            rates.append(float(np.linalg.norm(correction)/dt))
            y[i]=p[i]+offset
        last=(l,q,valid)
    assert max(rates)<=cap+1e-9
    return y,dict(triggers=trigger,invalid_lio_intervals=stale,max_lio_source_age_s=max(age),max_unwind_m_s=max(rates),threshold_m=THRESHOLD_M,cap_m_s=cap)
def run(arm,out,case):
    j=json.loads((arm/'JOINT-report.json').read_text());W=np.array(j['T_map_world'])
    t,p,r=load(arm/'run/hf_local.tum');lt,lp,lr=load(arm/'run/lio_local.tum')
    mask=(t>=PLAN['approval_ns'])&(t>=lt[1]);t,p,r=t[mask],p[mask],r[mask];assert len(t)>10000
    p=p@W[:3,:3].T+W[:3,3];r=W[:3,:3]@r
    gap=PLAN['largest_fixed_gap'];b=gap['source_ns']
    windows={'all':np.ones(len(t)-1,bool),'gap':(t[1:]>=gap['previous_source_ns'])&(t[1:]<b),'recovery_5s':(t[1:]>=b)&(t[1:]<=b+5*10**9),'recovery_30s':(t[1:]>=b)&(t[1:]<=b+30*10**9)}
    raw,rot=steps(p,r);out.mkdir(parents=True,exist_ok=True)
    z=dict(stage='Map-3-F3-translation-only-output',case=case,source_time_only=True,raw_hf_untouched=True,
        passthrough_orientation_exact=True,no_graph_feedback=True,continuous_truth=False,online_qualified=False,
        actual_graph_factors=j['actual_graph_factors'],original_map_count_screen_pass=j.get('original_map_count_screen_pass'),
        raw={k:dict(step_m=stats(raw[m]),step_deg=stats(rot[m])) for k,m in windows.items()},profiles={},promotion=False)
    for name,cap in CAPS.items():
        y,q=filtered(t,p,r,lt,lp,lr,cap)
        # Include the recovery event (when present) in the independently
        # truncated causal prefix, rather than testing only a quiet prefix.
        n=min(np.searchsorted(t,b+5*10**9),len(t)-1);end=np.searchsorted(lt,t[n-1],side='right')
        a,_=filtered(t[:n],p[:n],r[:n],lt[:end],lp[:end],lr[:end],cap);assert np.array_equal(a,y[:n])
        e=np.linalg.norm(y-p,axis=1);step=np.linalg.norm(np.diff(y,axis=0),axis=1)
        at={}
        for sec in (0,1,5,10,30,60):
            i=min(np.searchsorted(t,b+sec*10**9),len(t)-1);at[str(sec)]=dict(position_m=float(e[i]),actual_s=float((t[i]-b)/1e9))
        if not q['triggers']:assert np.array_equal(y,p)
        z['profiles'][name]=dict(diagnostics=q,causal_prefix_pass=True,orientation_delta_deg=0.,
            windows={k:dict(step_m=stats(step[m]),step_deg=stats(rot[m]),raw_position_difference_m=stats(e[1:][m])) for k,m in windows.items()},
            raw_position_difference_after_recovery=at,changed_samples=int(np.count_nonzero(e>1e-10)))
        from scipy.spatial.transform import Rotation as R
        with (out/f'{name}-translation-map-imu.tum').open('w') as f:
            for ti,row in zip(t,np.c_[y,R.from_matrix(r).as_quat()]):
                f.write(f'{ti//10**9}.{ti%10**9:09d} '+' '.join(f'{x:.9f}' for x in row)+'\n')
    (out/'report.json').write_text(json.dumps(z,indent=2,allow_nan=False)+'\n');print(json.dumps(z,indent=2))
if __name__=='__main__':run(Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3])
