"""Paired independent survey evaluation, fixed map gauge and separate ellipsoidal georef diagnostics."""
import argparse,bisect,hashlib,json,pathlib,sys
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_eval import load
from c0b3c_reference import ref,stats,require
HERE=pathlib.Path(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
def run(a):
    a.out.mkdir(parents=True,exist_ok=True)
    r=read(HERE/'a2c0c1-request.json');cal=read(HERE/'c0b3c-reference-result.json');official=read(HERE/'a2c0b3c-reference-request.json')
    clean=read(a.clean/'native-qualification.json');joint=read(a.joint/'native-qualification.json')
    require(clean['native_audit_pass'] and joint['native_audit_pass'] and clean['map_factors']==joint['map_factors']==547 and clean['gnss_factors']==0 and joint['gnss_factors']>1000,'native paired validation')
    G=read(a.fixture/'georef.json');gn=read(a.fixture/'gnss.json');gts=[int(x['source_ns']) for x in gn['rows']]
    require(G['qualified'] and not G['query_fit'] and not G['checkpoint_fit'] and joint['gnss_factors']==len(gts),'independent georegistration and fix count')
    require(read(a.clean/'fixture-manifest.json')==read(a.joint/'fixture-manifest.json')==read(a.fixture/'fixture-manifest.json'),'same inputs')
    b=load(a.clean/'clean/map_world.csv');c=load(a.joint/'joint/map_world.csv');bb=load(a.clean/'clean/propagated.csv');cc=load(a.joint/'joint/propagated.csv')
    require(b.keys()==c.keys() and bb.keys()==cc.keys(),'exact paired common state coverage')
    reg=next(iter(b));pre=[t for t in bb if t<=int(gn['rows'][0]['delivery_ns'])]
    x=np.array([bb[t] for t in pre]);y=np.array([cc[t] for t in pre]);prepos=float(np.sqrt(np.mean(np.sum((x[:,:3]-y[:,:3])**2,axis=1))));preangle=float(np.sqrt(np.mean(((Rotation.from_quat(x[:,3:]).inv()*Rotation.from_quat(y[:,3:])).magnitude()*180/np.pi)**2)))
    equivalent=prepos<=.1 and preangle<=1.
    controls,tt,truth=ref(a.official/'ground_truth/construction_seq2.csv',official['seq2_csv_sha256'])
    # Official evaluator implementation, copied from pinned source; do not fit coordinates using query controls.
    sys.path.insert(0,str(a.official/'eval'));from coords import enu_to_latlon,latlon_to_utm
    U=np.array(cal['map_gravity_aligned_T_utm_map']);E=np.array(G['T_enu_map']);lever=np.array(official['base_center_in_imu_m'])
    def base(p):return p[:3]+Rotation.from_quat(p[3:]).apply(lever)
    def survey(p):
        x=base(p);return U[:3,:3]@x+U[:3,3]
    def enu_utm(p,offset):
        x=base(p);e=E[:3,:3]@x+E[:3,3];lat,lon,h=enu_to_latlon(e,*G['origin_lat_lon_ellipsoid_h']);z=np.array(latlon_to_utm(lat,lon,h));z[2]-=offset;return z
    holes=[(u,v) for u,v in zip(gts,gts[1:]) if v-u>1000000000];require(len(holes)==1,'fixed GNSS outage')
    firstlast,recovery=holes[0];common=list(b);rows=[]
    for cp,t,z in zip(controls,tt,truth):
        if not common[0]<=t<=common[-1]:continue
        k=bisect.bisect_left(common,t);n=min(common[max(k-1,0):min(k+1,len(common))],key=lambda v:abs(v-t))
        if abs(n-t)>official['max_timestamp_association_ns']:continue
        scope='before_outage' if t<=firstlast else 'outage' if t<recovery else 'after_recovery'
        u=survey(b[n])-z;v=survey(c[n])-z
        rows.append(dict(point_id=cp['point_id'],env=cp['env'],unseen=cp['point_id'] not in official['map_fit_control_ids'],phase=scope,stamp_ns=str(n),control_ns=str(t),dt_ms=(n-t)*1e-6,clean_error_m=u.tolist(),joint_error_m=v.tolist(),clean_enu_geoid48p5_error_m=(enu_utm(b[n],48.5)-z).tolist(),joint_enu_geoid48p5_error_m=(enu_utm(c[n],48.5)-z).tolist(),clean_enu_geoid48p22_error_m=(enu_utm(b[n],48.22)-z).tolist(),joint_enu_geoid48p22_error_m=(enu_utm(c[n],48.22)-z).tolist()))
    groups={}
    for key,pred in [('all',lambda x:True),('indoor',lambda x:x['env']=='indoor'),('transition',lambda x:x['env']=='transition'),('outdoor',lambda x:x['env']=='outdoor'),('unseen',lambda x:x['unseen']),*( (v,lambda x,v=v:x['phase']==v) for v in ('before_outage','outage','after_recovery'))]:
        group=[row for row in rows if pred(row)]
        if group:
            u=stats(np.array([z['clean_error_m'] for z in group]));v=stats(np.array([z['joint_error_m'] for z in group]))
            groups[key]=dict(map_only=u,joint=v,rmse_improvement_m=u['rmse_m']-v['rmse_m'])
        else:groups[key]={'n':0}
    def steps(p,start,end):
        t=np.array(list(p),dtype=np.int64);v=np.array(list(p.values()));s=np.linalg.norm(np.diff(v[:,:3],axis=0),axis=1);mask=(t[1:]>=start)&(t[1:]<=end)
        return dict(max_m=float(s[mask].max()),p99_m=float(np.percentile(s[mask],99)),count=int(mask.sum()))
    georef_sensitivity={str(h):{k:stats(np.array([z[f'{k}_enu_geoid{str(h).replace(".","p")}_error_m'] for z in rows])) for k in ('clean','joint')} for h in (48.5,48.22)}
    q=dict(experiment_id=r['experiment_id'],paired_controls=len(rows),native_audits_pass=True,baseline_equivalence_pass=equivalent,pre_gnss_equivalence=dict(n=len(pre),position_rms_m=prepos,angle_rms_deg=preangle),comparison_qualified=bool(equivalent and len(rows)==len(controls)),primary_reference='fixed Seq1 survey map-to-UTM transform from prior C2; not input to native graph',georef_sensitivity=georef_sensitivity,georef_height_policy='primary physical GNSS sidecar minus official GNSS approximation 48.5m; 48.22m official SLAM convention reported only as sensitivity; neither selected using query truth',groups=groups,controls=rows,map_only=clean,joint=joint,source_fixed_gap_s=(recovery-firstlast)*1e-9,recovery_window_steps=dict(map_only=steps(bb,recovery,recovery+5000000000),joint=steps(cc,recovery,recovery+5000000000)),map_registration_s=(reg-int(read(a.fixture/'sensor/live-receipt.json')['origin_ns']))*1e-9,query_fit=False,query_truth_used_in_estimator=False,promotion=False)
    (a.out/'qualification.json').write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(json.dumps(q),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('clean','joint','fixture','official','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    run(p.parse_args())
