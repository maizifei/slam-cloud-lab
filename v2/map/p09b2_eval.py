"""Native closed-feedback diagnostic comparison on held-out physical controls; no trajectory fit."""
import argparse,pathlib,sys,collections
import numpy as np
from scipy.spatial.transform import Rotation
from p08_prepare import read,write,check_manifest,require
from p09a_eval import arrays,local_ref,steps,innovations,nearest
from p09a_policy import spec as recovery_spec,expected
from p09b2_prepare import spec
from c0b3c2_eval import load
from c0b3c_reference import ref,stats
HERE=pathlib.Path(__file__).resolve().parent
def main(a):
    check_manifest(a.base);gn=read(a.base/'gnss-all.json');init=read(a.base/'motion-init.json');s0,s1=map(int,gn['outage_ns']);r=recovery_spec();qual={};tracks={};receipts={};recovery={};continuous={}
    for k in ('gnss','full','light'):
        d=getattr(a,k);q=read(d/'native-qualification.json');require(q['native_audit_pass'] and q['native_policy_audit_pass'] and q['profile']=='ramp3' and q['enu_registration_ns']==init['delivery_ns'],'common native graph')
        require(q['map_factors']==0 if k=='gnss' else q['map_factors']>0 and q['live_matcher'] and q['feedback']['source_state_witness'],'actual map feedback')
        p=load(d/k/'enu_world.csv');tracks[k]=arrays(p);qual[k]=q
        if k!='gnss':receipts[k]=read(d/k/'live-receipt.json')
    require(all(np.array_equal(tracks['gnss'][0],z[0]) for z in tracks.values()) and len({q['gnss_factors'] for q in qual.values()})==1,'common timeline and fixed factors')
    ts=tracks['gnss'][0];lp,lq,info=local_ref(a.base,ts,r['shadow']);limits=r['screens'];fixes,_=expected(a.base,'nominal');lever=np.array(read(HERE/'a2c0c1-request.json')['antenna_in_imu_m'])
    for k,(_,p) in tracks.items():
        st=steps(ts,p,lp,lq,s1,s1+15_000_000_000);inv=innovations(ts,p,fixes,s1,limits,lever)
        recovery[k]=dict(recovery_15s=st,innovation=inv,strict_pass=st['max_step_m']<=limits['recovery_max_step_m'] and st['max_motion_proxy_residual_m']<=limits['recovery_max_nonphysical_step_m'] and inv['settle_s'] is not None and inv['settle_s']<=limits['max_settle_s'] and inv['terminal_5s']['rmse_m']<=limits['terminal_antenna_innovation_rmse_m'])
        continuous[k]=steps(ts,p,lp,lq,ts[1],ts[-1])
    prior=read(HERE/'a2c0b3c-reference-request.json');sys.path.insert(0,str(a.official/'eval'));from coords import enu_to_latlon,latlon_to_utm
    c,ct,z=ref(a.official/'ground_truth/construction_seq2.csv',prior['seq2_csv_sha256']);require(len(ct)==16 and ts[0]<=ct[0] and ts[-1]>=ct[-1],'16 common physical controls')
    lever=np.array(prior['base_center_in_imu_m']);rows=[]
    for item,t,truth in zip(c,ct,z):
        i=nearest(ts,t);require(abs(ts[i]-t)<=prior['max_timestamp_association_ns'],'survey association')
        row=dict(point_id=item['point_id'],env=item['env'],phase='before_outage' if t<=s0 else 'outage' if t<s1 else 'after_recovery',stamp_ns=str(t),errors={})
        for h in (48.5,48.22):
            row['errors'][str(h)]={}
            for k,(_,p) in tracks.items():
                v=p[i];b=v[:3]+Rotation.from_quat(v[3:]).apply(lever);xyz=np.array(latlon_to_utm(*enu_to_latlon(b,*gn['origin'])))
                row['errors'][str(h)][k]=(xyz-truth-[0,0,h]).tolist()
        rows.append(row)
    groups={}
    for h in ('48.5','48.22'):
        groups[h]={}
        for name,flt in [('all',lambda row:True),('outage',lambda row:row['phase']=='outage'),('before_outage',lambda row:row['phase']=='before_outage'),('after_recovery',lambda row:row['phase']=='after_recovery'),('indoor',lambda row:row['env']=='indoor'),('outdoor',lambda row:row['env']=='outdoor'),('transition',lambda row:row['env']=='transition')]:
            sub=[x for x in rows if flt(x)];groups[h][name]={k:stats(np.array([x['errors'][h][k] for x in sub])) for k in tracks} if sub else {}
    # No map before first actual delivered factor: independent GNSS-only equivalence.
    pre=ts<min(int(x['delivered'][0][1]) for x in receipts.values())
    def compare(x,y,m):
        a=tracks[x][1][m];b=tracks[y][1][m];d=np.linalg.norm(a[:,:3]-b[:,:3],axis=1);ang=np.degrees((Rotation.from_quat(a[:,3:]).inv()*Rotation.from_quat(b[:,3:])).magnitude())
        return dict(n=len(d),rms_m=float(np.sqrt(np.mean(d*d))),p95_m=float(np.percentile(d,95)),max_m=float(d.max()),angle_rms_deg=float(np.sqrt(np.mean(ang*ang))))
    pre_map={k:compare(k,'gnss',pre) for k in ('full','light')}
    pair={k:compare(k,'gnss',(ts>s0)&(ts<s1)) for k in ('full','light')};pair['light_vs_full']=compare('light','full',(ts>s0)&(ts<s1))
    q=dict(experiment_id=spec()['experiment_id'],comparison_qualified=all(v['rms_m']<=.05 and v['angle_rms_deg']<=.5 for v in pre_map.values()),paired_controls=16,groups=groups,controls=rows,native=qual,pre_map_equivalence=pre_map,outage_track_disagreement=pair,recovery=recovery,continuity=continuous,motion_reference=info,source_fixed_gap_s=(s1-s0)*1e-9,query_truth_fit=False,real_time_qualified=False,map_covariance_qualified=False,promotion=False)
    a.out.mkdir(parents=True,exist_ok=True);write(a.out/'qualification.json',q)
    print('B2 native qualification',q['comparison_qualified'],'strict recovery',{k:v['strict_pass'] for k,v in recovery.items()},flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('base','gnss','full','light','official','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    main(p.parse_args())
