"""H2: gap/relative-motion attribution and raw IMU static-window evidence.
A6: independently score accepted A5 poses with nominal reference, not promote.
"""
import sys,csv,collections
from pathlib import Path
import numpy as np
from common import Tape,pose,delta,stats,reference,hf_tape,E,read,write,lines,sha
REF_LIMIT=150_000_000
def h2(ds,original,h0,evalroot,out):
    sr=read(original/'raw-source.json');r=read(h0/'arm/H0-report.json');assert sr['dataset']==r['dataset']==ds
    l=read(h0/'arm/lio-roster.json');L=Tape([x['stamp_ns'] for x in l],[x['normalized_pose'] for x in l]);H=hf_tape(h0);R=reference(evalroot,ds)
    imu=list(csv.DictReader((original/'raw-imu.csv').open()));it=np.array([int(x['stamp_ns']) for x in imu],np.int64)
    raw=np.array([[float(x[k]) for k in ('ax_raw','ay_raw','az_raw','gx_raw','gy_raw','gz_raw')] for x in imu])
    assert len(it)==sr['imu_count']==r['source_plan']['raw_imu_count'] and np.all(np.diff(it)>0)
    assert np.array_equal(np.loadtxt(h0/'arm/run/imu_received_ns.txt',dtype=np.int64),it)
    origin=int(it[0]);invE=np.linalg.inv(E())
    def triple(t):
        a,_=L.at(t,250_000_000);b,_=H.at(t,100_000_000);c,_=R.at(t,REF_LIMIT)
        return (a,b,None if c is None else c@invE)
    # Equal epochs from immutable source seconds; no future extrapolation.
    samples=[]
    for t0 in range(origin,int(it[-1])+1,1_000_000_000):
        a,b,c=triple(t0)
        if a is not None and b is not None:samples.append((t0,a,b,c))
    ref=[x for x in samples if x[3] is not None];assert ref
    anchor=ref[0];A=anchor[3]@np.linalg.inv(anchor[1]);B=anchor[3]@np.linalg.inv(anchor[2])
    data=[]
    for t,a,b,c in samples:
        z=dict(stamp_ns=t,offset_s=(t-origin)/1e9,hf_vs_lio_one_anchor=delta(A@a,B@b),reference_qualified=c is not None)
        if c is not None:z.update(lio_vs_nominal_reference=delta(A@a,c),hf_vs_nominal_reference=delta(B@b,c))
        data.append(z)
    gaps=[]
    for x,y in sr['imu_gaps_over_100ms']:
        # Epoch pairs near each gap; no interpolation across a gap or missing reference.
        before=[v for v in samples if v[0]<x and x-v[0]<=3_000_000_000]
        if not before:continue
        t0,a0,b0,c0=before[-1];win=[]
        for seconds in (1,2,5,10,20,30):
            target=y+seconds*1_000_000_000
            candidates=[v for v in samples if v[0]>=target and v[0]-target<=1_000_000_000]
            if not candidates:continue
            t,a,b,c=candidates[0];al=np.linalg.inv(a0)@a;bh=np.linalg.inv(b0)@b
            z=dict(after_gap_target_s=seconds,epoch_ns=t,actual_after_gap_s=(t-y)/1e9,raw_lio_motion_m=float(np.linalg.norm(al[:3,3])),
                hf_motion_m=float(np.linalg.norm(bh[:3,3])),hf_lio_relative_disagreement=delta(al,bh))
            if c0 is not None and c is not None:
                cr=np.linalg.inv(c0)@c;z.update(nominal_reference_motion_m=float(np.linalg.norm(cr[:3,3])),lio_relative_to_reference=delta(al,cr),hf_relative_to_reference=delta(bh,cr))
            win.append(z)
        gaps.append(dict(raw_gap_ns=y-x,source_start_ns=x,source_end_ns=y,before_epoch_ns=t0,post_gap=win))
    # Independent reference stationarity evidence: entire 2s window, no reference
    # trajectory extrapolation, no tuning or estimating scale against HF accuracy.
    static=[];dynamic=0;unqualified=0
    for t in range(origin,int(it[-1])-2_000_000_000,2_000_000_000):
        poses=[R.at(t+j*200_000_000,REF_LIMIT)[0] for j in range(11)]
        if any(a is None for a in poses):unqualified+=1;continue
        d=[delta(poses[0],a) for a in poses]
        if max(a['m'] for a in d)>.05 or max(a['deg'] for a in d)>2:dynamic+=1;continue
        i,j=np.searchsorted(it,[t,t+2_000_000_000]);v=raw[i:j]
        if len(v)<300 or np.diff(it[i:j]).max()>20_000_000:unqualified+=1;continue
        static.append(dict(offset_s=(t-origin)/1e9,n=len(v),raw_accel_mean=v[:,:3].mean(0).tolist(),raw_accel_mean_norm=float(np.linalg.norm(v[:,:3].mean(0))),
            raw_accel_norm_std=float(np.std(np.linalg.norm(v[:,:3],axis=1))),raw_gyro_mean_norm=float(np.linalg.norm(v[:,3:].mean(0)))))
    first=raw[it-origin<1_000_000_000];groups={}
    for name,subset in [('all',data),('first60',[z for z in data if z['offset_s']<60]),('after60',[z for z in data if z['offset_s']>=60])]:
        q=[z for z in subset if z['reference_qualified']]
        groups[name]=dict(n=len(subset),ref_n=len(q),HF_LIO_one_anchor_m=stats([z['hf_vs_lio_one_anchor']['m'] for z in subset]),
            native_LIO_nominal_reference_m=stats([z['lio_vs_nominal_reference']['m'] for z in q]),HF_nominal_reference_m=stats([z['hf_vs_nominal_reference']['m'] for z in q]))
    out.mkdir(exist_ok=True,parents=True);write(out/'samples.json',data);write(out/'static-windows.json',static)
    rep=dict(stage='Map-4-H2',dataset=ds,one_common_reference_epoch_ns=int(anchor[0]),no_trajectory_fit=True,relative_motion_groups=groups,gap_windows=gaps,
      stationary_window_count=len(static),dynamic_window_count=dynamic,unqualified_static_window_count=unqualified,static_raw_accel_mean_norm=stats([x['raw_accel_mean_norm'] for x in static]),
      static_gyro_mean_norm=stats([x['raw_gyro_mean_norm'] for x in static]),first_1s_raw_mean_accel=first[:,:3].mean(0).tolist(),first_1s_raw_mean_norm=float(np.linalg.norm(first[:,:3].mean(0))),
      stationary_evidence_available=bool(static),raw_scale_hypothesis_not_verified=True,physical_scale_and_axes_not_certified=True,nominal_reference_only=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',rep);print(rep,flush=True)
def a6(ds,case,old,causal,evalroot,out):
    a=read(old/'report.json');b=read(causal/'report.json');assert a['dataset']==b['dataset']==ds and a['map_case']==b['map_case']==case
    X=lines(old/'matching.jsonl');Y=lines(causal/'rows.jsonl');assert len(X)==len(Y) and all(x['bin']==y['bin'] and x['stamp_ns']==y['stamp_ns'] for x,y in zip(X,Y))
    R=reference(evalroot,ds);E1=np.linalg.inv(E());records=[]
    for x,y in zip(X,Y):
        if not x['attempted']:continue
        t=x['stamp_ns'];ref,gap=R.at(t,REF_LIMIT);z=dict(bin=x['bin'],stamp_ns=t,fixed_accepted=x['status']=='accepted',causal_accepted=y['status']=='accepted',reference_qualified=ref is not None,reference_bracket_ns=gap)
        if ref is not None:
            T=ref@E1
            for name,row in [('fixed',x),('causal',y)]:
                if row['status']=='accepted':
                    s=row['geometry'];eig=s.get('scaled_information_eigenvalues',[])
                    z[name]=dict(pose_error=delta(np.array(row['T_map_imu']),T),plane_rms_m=s.get('plane_rms_m'),support_fraction=s.get('fraction'),scaled_info_min_eigenvalue=eig[0] if eig else None,
                        scaled_info_condition=float(eig[-1]/eig[0]) if eig and eig[0]>0 else None)
        records.append(z)
    assert len(records)==a['attempted']==b['attempted']
    groups={}
    for name,sel in [('fixed',[z for z in records if z['fixed_accepted']]),('causal',[z for z in records if z['causal_accepted']]),('new',[z for z in records if z['causal_accepted'] and not z['fixed_accepted']]),('common',[z for z in records if z['causal_accepted'] and z['fixed_accepted']])]:
        which='fixed' if name=='fixed' else 'causal';q=[z[which] for z in sel if z['reference_qualified']]
        groups[name]=dict(accepted=len(sel),reference_qualified=len(q),position_nominal_reference_m=stats([z['pose_error']['m'] for z in q]),
            rotation_nominal_reference_deg=stats([z['pose_error']['deg'] for z in q]),plane_residual_m=stats([z['plane_rms_m'] for z in q if z['plane_rms_m'] is not None]),
            scaled_info_condition=stats([z['scaled_info_condition'] for z in q if z['scaled_info_condition'] is not None]))
    out.mkdir(exist_ok=True,parents=True);write(out/'per-epoch.json',records);rep=dict(stage='Map-4-A6',dataset=ds,map_case=case,attempted=len(records),
        reference_qualified=sum(z['reference_qualified'] for z in records),groups=groups,unscored_observations_retained=True,covariance_certified=False,nominal_reference_only=True,
        no_reference_in_matcher=True,formal_accuracy=False,hf_factor_admission=False,promotion=False)
    write(out/'report.json',rep);print(rep,flush=True)
if __name__=='__main__':
    mode,ds,*a=sys.argv[1:]
    if mode=='h2':h2(ds,*map(Path,a))
    elif mode=='a6':a6(ds,a[0],*map(Path,a[1:]))
