"""Independent evaluator only; no query trajectory fitting or map feedback to either arm."""
import argparse,bisect,csv,json,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c_reference import ref,stats,require
HERE=pathlib.Path(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
def load(p):
    rows=list(csv.DictReader(p.open()))
    t=[int(x['stamp_ns']) for x in rows];v=np.array([[float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')] for x in rows])
    require(len(t)>0 and len(set(t))==len(t) and all(a<b for a,b in zip(t,t[1:])) and np.isfinite(v).all() and np.max(abs(np.linalg.norm(v[:,3:],axis=1)-1))<.002,'valid sorted pose tape')
    return dict(zip(t,v))
def transform(p,registration,utm,lever):
    R=Rotation.from_quat(registration[3:])
    x=p[:3]+Rotation.from_quat(p[3:]).apply(lever)
    return utm[:3,:3]@(R.apply(x)+registration[:3])+utm[:3,3]
def main():
    p=argparse.ArgumentParser()
    for k in ('on','off','official','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    r=read(HERE/'a2c0b3c2-request.json');spec=read(HERE/'a2c0b3c-reference-request.json');cal=read(HERE/'c0b3c-reference-result.json')
    require(cal['reference_preflight_pass'] and cal['map_sha256']==r['map_sha256']==spec['map_sha256'] and cal['official_revision']==spec['official_revision'],'frozen calibration')
    s=read(a.on/'live-source-receipt.json');require(s==read(a.off/'live-source-receipt.json') and s['source_manifest_sha256']==r['source_manifest_sha256'],'same exact data both arms')
    onq=read(a.on/'live-runtime-qualification.json');offq=read(a.off/'live-runtime-qualification.json');require(onq['diagnostic_pass'] and offq['diagnostic_pass'] and offq['map_factors']==0,'both native audit passes')
    on=load(a.on/'clean/propagated.csv');off=load(a.off/'map_off/propagated.csv');glob=load(a.on/'clean/map_world.csv');g=load(a.on/'clean/registration.csv');require(len(g)==1,'one actual map registration')
    reg=next(iter(g));T=g[reg];require(reg==int(onq['registration_ns']),'registered time identity')
    pre=sorted(n for n in on.keys()&off.keys() if n<reg);require(len(pre)>1000,'common local-only prefix')
    z=np.array([on[n] for n in pre]);w=np.array([off[n] for n in pre]);equiv_position=float(np.sqrt(np.mean(np.sum((z[:,:3]-w[:,:3])**2,axis=1))));equiv_angle=float(np.sqrt(np.mean(((Rotation.from_quat(z[:,3:]).inv()*Rotation.from_quat(w[:,3:])).magnitude()*180/np.pi)**2)))
    equivalent=equiv_position<=r['baseline_equivalence_m_rms'] and equiv_angle<=r['baseline_equivalence_deg_rms']
    controls,stamps,truth=ref(a.official/'ground_truth/construction_seq2.csv',spec['seq2_csv_sha256'])
    common=sorted(glob.keys()&off.keys());require(common and common[0]==reg,'common map-world window')
    U=np.array(cal['map_gravity_aligned_T_utm_map']);lever=np.array(spec['base_center_in_imu_m']);identity=np.array([0,0,0,0,0,0,1.]);rows=[];pairs=[]
    for c,t,x in zip(controls,stamps,truth):
        row=dict(point_id=c['point_id'],env=c['env'],checkpoint_ns=str(t),unseen=c['point_id'] not in spec['map_fit_control_ids'],status='unmatched')
        if t<common[0]:row['status']='before_registration'
        elif t>common[-1]:row['status']='after_common_tail'
        else:
            i=bisect.bisect_left(common,t);n=min(common[max(0,i-1):min(len(common),i+1)],key=lambda v:abs(v-t))
            if abs(n-t)<=spec['max_timestamp_association_ns']:
                # Map-off is never given the map registration during execution; only this evaluator shares the initial gauge.
                u=transform(glob[n],identity,U,lever)-x;v=transform(off[n],T,U,lever)-x
                row.update(status='paired',pose_ns=str(n),dt_ms=(n-t)/1e6,map_on_error_m=u.tolist(),map_off_error_m=v.tolist(),map_on_norm_m=float(np.linalg.norm(u)),map_off_norm_m=float(np.linalg.norm(v)),improvement_m=float(np.linalg.norm(v)-np.linalg.norm(u)))
                pairs.append((row,u,v))
            else:row['status']='timestamp_gap'
        rows.append(row)
    groups={}
    for name,pred in [('all',lambda x:True),('indoor',lambda x:x['env']=='indoor'),('transition',lambda x:x['env']=='transition'),('outdoor',lambda x:x['env']=='outdoor'),('unseen',lambda x:x['unseen'])]:
        b=[(u,v) for c,u,v in pairs if pred(c)]
        if b:
            x=stats(np.array([u for u,v in b]));y=stats(np.array([v for u,v in b]));groups[name]=dict(map_on=x,map_off=y,rmse_improvement_m=y['rmse_m']-x['rmse_m'])
        else:groups[name]=dict(n=0)
    q=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,native_audits_pass=True,geometry_timing_screen_pass=onq['geometry_timing_screen_pass'],baseline_equivalence_pass=equivalent,baseline_preapproval=dict(n=len(pre),position_rms_m=equiv_position,angle_rms_deg=equiv_angle),paired_controls=len(pairs),independent_checkpoint_comparison_qualified=bool(equivalent and pairs),reference_scope=cal['reference_scope'],registration_ns=str(reg),calibration_validation=cal['map_validation'],groups=groups,controls=rows,map_factors=onq['map_factors'],query_pose_fit=False,query_truth_used_in_estimator=False,gnss_enabled=False,promotion=False)
    (a.out/'qualification.json').write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(json.dumps(q),flush=True)
if __name__=='__main__':main()
