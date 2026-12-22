"""Recovery comparison: raw HF, receiver innovation, causal LIO motion proxy, shadow output.
Shadow is an evaluator-side forward prototype, never fed back into the graph or claimed ROS output.
"""
import argparse,bisect,json,pathlib,sys,zipfile
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_eval import load
from c0b3c_reference import ref,stats,require
from c0b3c2_prepare import get
from p08_prepare import check_manifest,read,write,sensor
from p09a_policy import spec,expected
HERE=pathlib.Path(__file__).resolve().parent
def cutvec(x,limit):
    a=np.linalg.norm(x);return x*min(1.,limit/max(a,1e-15))
def local_ref(base,ts,cfg):
    # At each IMU output, only LIO packets whose actual delivery tick preceded this output are visible.
    s,local,imus=sensor(base);lt=np.array([t for t,p in local],dtype=np.int64);lp=np.array([p for _,p in local]);it=np.array([t for t,_ in imus],dtype=np.int64)
    ticks=it[np.searchsorted(it,lt+50000000)]
    i=np.searchsorted(ticks,ts,side='left')-1;require(np.min(i)>=1,'local motion reference coverage')
    horizon=(ts-lt[i])*1e-9;require(float(horizon.max())<=cfg['max_extrapolation_s'],'causal extrapolation horizon')
    dt=(lt[i]-lt[i-1])*1e-9;vel=(lp[i,:3]-lp[i-1,:3])/dt[:,None];rates=np.linalg.norm(vel,axis=1);vel*=np.minimum(1.,cfg['max_local_speed_mps']/np.maximum(rates,1e-12))[:,None]
    lrot=Rotation.from_quat(lp[i,3:]);prior=Rotation.from_quat(lp[i-1,3:]);rv=(prior.inv()*lrot).as_rotvec()/dt[:,None];rates2=np.linalg.norm(rv,axis=1);rv*=np.minimum(1.,cfg['max_local_angular_radps']/np.maximum(rates2,1e-12))[:,None]
    return lp[i,:3]+vel*horizon[:,None],(lrot*Rotation.from_rotvec(rv*horizon[:,None])).as_quat(),dict(max_horizon_s=float(horizon.max()),clipped_velocity_ticks=int(np.sum(rates>cfg['max_local_speed_mps'])),clipped_rotation_ticks=int(np.sum(rates2>cfg['max_local_angular_radps'])))
def arrays(p):return np.array(list(p),dtype=np.int64),np.array(list(p.values()))
def shadow(ts,raw,lp,lq,activate,cfg):
    out=raw.copy();j=int(np.searchsorted(ts,activate,side='right'));require(j>0 and j<len(ts),'shadow activation')
    # Anchor to the last published raw pose. Update predicted local motion and bounded correction separately.
    prev=Rotation.from_quat(out[j-1,3:]);lr=Rotation.from_quat(lq[j-1]);rr=Rotation.from_quat(raw[j:,3:]);lrall=Rotation.from_quat(lq[j:])
    max_c=0.;max_rot=0.
    for k in range(j,len(ts)):
        dt=(ts[k]-ts[k-1])*1e-9;cur=lrall[k-j];align=prev*lr.inv();pred=out[k-1,:3]+align.apply(lp[k]-lp[k-1]);rp=align*cur
        correction=cutvec(raw[k,:3]-pred,cfg['correction_speed_mps']*dt);rotcor=cutvec((rp.inv()*rr[k-j]).as_rotvec(),cfg['correction_yaw_radps']*dt)
        out[k,:3]=pred+correction;prev=rp*Rotation.from_rotvec(rotcor);out[k,3:]=prev.as_quat();lr=cur
        max_c=max(max_c,float(np.linalg.norm(correction)/dt));max_rot=max(max_rot,float(np.linalg.norm(rotcor)/dt))
    return out,dict(first_active_ns=str(ts[j]),max_correction_mps=max_c,max_rotation_correction_radps=max_rot,raw_state_unchanged=True,offline_causal_prototype=True)
def steps(ts,p,lp,lq,start,end):
    m=(ts[1:]>=start)&(ts[1:]<=end);ii=np.flatnonzero(m);require(len(ii)>0,'step window')
    dx=p[ii+1,:3]-p[ii,:3];dL=lp[ii+1]-lp[ii];align=Rotation.from_quat(p[ii,3:])*Rotation.from_quat(lq[ii]).inv();proxy=dx-align.apply(dL);n=np.linalg.norm(dx,axis=1);c=np.linalg.norm(proxy,axis=1);j=int(np.argmax(n));k=int(np.argmax(c))
    return dict(count=len(ii),max_step_m=float(n[j]),peak_step_ns=str(ts[ii[j]+1]),peak_step_dt_ms=float((ts[ii[j]+1]-ts[ii[j]])*1e-6),peak_step_vector_m=dx[j].tolist(),p99_step_m=float(np.percentile(n,99)),max_motion_proxy_residual_m=float(c[k]),peak_motion_proxy_residual_ns=str(ts[ii[k]+1]),p99_motion_proxy_residual_m=float(np.percentile(c,99)),motion_proxy='causal constant-velocity LIO extrapolation, not exact HF correction')
def nearest(ts,t):
    k=np.searchsorted(ts,t);return k if k==0 else len(ts)-1 if k==len(ts) else k if ts[k]-t<t-ts[k-1] else k-1
def innovations(ts,poses,fixes,source_start,cfg,lever):
    a=[]
    for e in fixes:
        t=int(e['source_ns'])
        if t<source_start or t>ts[-1]:continue
        # Last output at or before source timestamp (no future state even by one tick).
        k=int(np.searchsorted(ts,t,side='right')-1);require(k>=0 and t-ts[k]<=13000000,'causal source pose')
        p=poses[k];ant=p[:3]+Rotation.from_quat(p[3:]).apply(lever);a.append((t,ant-np.array(e['position_m'])))
    t=np.array([x[0] for x in a],dtype=np.int64);e=np.array([x[1] for x in a]);n=np.linalg.norm(e,axis=1)
    window=int(cfg['settled_window_s']*1e9);settle=None
    for i,u in enumerate(t):
        j=np.searchsorted(t,u+window,side='left')
        if j<len(t) and t[j]-u<=window+110000000 and np.all(n[i:j+1]<=cfg['settled_antenna_innovation_threshold_m']) and np.max(np.diff(t[i:j+1]))<=250000000:settle=float((u-source_start)*1e-9);break
    end=t>=t[-1]-5_000_000_000
    return dict(first_innovation_m=e[0].tolist(),first_norm_m=float(n[0]),first_5s=stats(e[t<=source_start+5_000_000_000]),terminal_5s=stats(e[end]),settle_s=settle,settle_confirmation_window_s=cfg['settled_window_s'],settle_threshold_m=cfg['settled_antenna_innovation_threshold_m'],source_time_innovation_not_truth=True)
def analyze(base,p,profile,refmotion=None,pre=None):
    r=spec();ts,raw=arrays(p);gn=read(base/'gnss-all.json');fixes,_=expected(base,'nominal');last,recovery=map(int,gn['outage_ns']);arrival=int(next(x['delivery_ns'] for x in fixes if int(x['source_ns'])==recovery))
    cfg=r['shadow'];lp,lq,info=local_ref(base,ts,cfg) if refmotion is None else refmotion;out,shadow_receipt=shadow(ts,raw,lp,lq,arrival,cfg)
    g=r['screens'];lever=np.array(read(HERE/'a2c0c1-request.json')['antenna_in_imu_m']);result={}
    for name,p0 in [('raw',raw),('shadow',out)]:
        st5=steps(ts,p0,lp,lq,recovery,recovery+5_000_000_000);st15=steps(ts,p0,lp,lq,recovery,recovery+15_000_000_000);innov=innovations(ts,p0,fixes,recovery,g,lever)
        result[name]=dict(recovery_5s=st5,recovery_15s=st15,innovation=innov,screen=dict(step=st15['max_step_m']<=g['recovery_max_step_m'],motion_proxy=st15['max_motion_proxy_residual_m']<=g['recovery_max_nonphysical_step_m'],settle=innov['settle_s'] is not None and innov['settle_s']<=g['max_settle_s'],terminal=innov['terminal_5s']['rmse_m']<=g['terminal_antenna_innovation_rmse_m']))
        result[name]['all_screens_pass']=all(result[name]['screen'].values())
    delta=np.linalg.norm(out[:,:3]-raw[:,:3],axis=1)
    result.update(profile=profile,shadow_receipt=shadow_receipt,motion_reference=info,first_recovery_source_ns=str(recovery),first_recovery_delivery_ns=str(arrival),shadow_max_raw_difference_m=float(delta.max()),shadow_terminal_raw_difference_m=float(delta[-1]),shadow_rms_difference_first_15s_m=float(np.sqrt(np.mean(delta[(ts>=recovery)&(ts<=recovery+15_000_000_000)]**2))))
    return result,ts,raw,out,(lp,lq,info)
def main(a):
    a.out.mkdir(parents=True,exist_ok=True);a.cache.mkdir(parents=True,exist_ok=True);r=spec();check_manifest(a.base);prior=read(HERE/'a2c0b3c-reference-request.json')
    with zipfile.ZipFile(get(r['p08_a'],a.cache)) as z:
        d=a.cache/'p08-a';d.mkdir(exist_ok=True)
        for f in ('gnss/enu_world.csv','native-qualification.json'):z.extract(f,d)
    with zipfile.ZipFile(get(r['p08_result'],a.cache)) as z:pq=json.loads(z.read('qualification.json'))
    p0=load(d/'gnss/enu_world.csv');require(pq['comparison_qualified'] and pq['native']['gnss']==read(d/'native-qualification.json'),'p08 actual baseline')
    result={};tracks={};prior_ts,prior_raw=arrays(p0);refmotion=local_ref(a.base,prior_ts,r['shadow']);prev,ts,raw,sh,_=analyze(a.base,p0,'p08-actual',refmotion);result['p08_actual']=prev
    gn=read(a.base/'gnss-all.json');recovery=int(gn['outage_ns'][1]);reg=int(read(a.base/'motion-init.json')['delivery_ns']);pre=ts<recovery;qual={}
    for k in r['profiles']:
        d=getattr(a,k);q=read(d/'native-qualification.json');require(q['native_audit_pass'] and q['native_policy_audit_pass'] and q['profile']==k and q['map_factors']==0,'native profile')
        p=load(d/'gnss/enu_world.csv');require(list(p)==list(p0),'exact common state coverage')
        q0,t,raw,sh,_=analyze(a.base,p,k,refmotion);result[k]=q0;tracks[k]=(raw,sh);qual[k]=q
        delta=np.linalg.norm(raw[pre,:3]-prior_raw[pre,:3],axis=1);da=(Rotation.from_quat(raw[pre,3:]).inv()*Rotation.from_quat(prior_raw[pre,3:])).magnitude()*180/np.pi
        q0['pre_recovery_equivalence']=dict(position_rms_m=float(np.sqrt(np.mean(delta**2))),angle_rms_deg=float(np.sqrt(np.mean(da**2))),n=int(pre.sum()))
    # Held-out survey control metrics using both frozen official height conventions; no query fit.
    sys.path.insert(0,str(a.official/'eval'));from coords import enu_to_latlon,latlon_to_utm
    c,ct,z=ref(a.official/'ground_truth/construction_seq2.csv',prior['seq2_csv_sha256']);origin=gn['origin'];lev=np.array(prior['base_center_in_imu_m'])
    require(ts[0]<=ct[0] and ts[-1]>=ct[-1] and len(ct)==16,'control coverage')
    survey={}
    for k,(raw,sh) in tracks.items():
        survey[k]={}
        for name,p in [('raw',raw),('shadow',sh)]:
            xyz=[]
            for t in ct:
                j=nearest(ts,t);require(abs(ts[j]-t)<=prior['max_timestamp_association_ns'],'survey association');v=p[j];b=v[:3]+Rotation.from_quat(v[3:]).apply(lev);xyz.append(latlon_to_utm(*enu_to_latlon(b,*origin)))
            x=np.array(xyz);survey[k][name]={str(h):stats(x-z-[0,0,h]) for h in (48.5,48.22)}
    equivalent=all(v['pre_recovery_equivalence']['position_rms_m']<=r['screens']['pre_recovery_position_rms_m'] and v['pre_recovery_equivalence']['angle_rms_deg']<=r['screens']['pre_recovery_angle_rms_deg'] for k,v in result.items() if k!='p08_actual')
    q=dict(experiment_id=r['experiment_id'],source_fixed_gap_s=(int(gn['outage_ns'][1])-int(gn['outage_ns'][0]))*1e-9,paired_controls=16,comparison_qualified=equivalent,results=result,native=qual,survey=survey,screen_thresholds=r['screens'],shadow_output_only=True,shadow_not_native_ros=True,no_query_fit=True,promotion=False)
    write(a.out/'qualification.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('base','nominal','ramp3','ramp8','official','cache','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    main(p.parse_args())
