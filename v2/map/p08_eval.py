"""Five-arm common physical-frame comparison; no fit to query truth.
A/D/E share GNSS motion initialization. B/C are exact previous measured map-start arms.
"""
import argparse,bisect,json,pathlib,sys,zipfile
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_eval import load
from c0b3c_reference import ref,stats,require
from p08_prepare import read,write,request,check_manifest,mat
from c0b3c2_prepare import get
HERE=pathlib.Path(__file__).resolve().parent
def run(a):
    a.out.mkdir(parents=True,exist_ok=True);a.cache.mkdir(parents=True,exist_ok=True);r=request();prior=read(HERE/'a2c0b3c-reference-request.json')
    check_manifest(a.base);check_manifest(a.map);src=read(a.base/'sensor/live-receipt.json');init=read(a.base/'motion-init.json');gns=read(a.base/'gnss-all.json');mapmeta=read(a.map/'map-input.json')
    s0,s1=map(int,gns['outage_ns']);g=[x for x in gns['rows'] if int(x['source_ns'])>int(init['delivery_ns'])]
    # Download historical B/C only in evaluator. Verify archive digest, not mutable external state.
    old={}
    for arm in ('clean','joint'):
        d=a.cache/arm;d.mkdir(exist_ok=True)
        with zipfile.ZipFile(get(r[arm],a.cache)) as z:
            for f in ('native-qualification.json','georef.json','fixture-manifest.json',f'{arm}/map_world.csv',f'{arm}/propagated.csv'):z.extract(f,d)
        old[arm]=d
    with zipfile.ZipFile(get(r['result'],a.cache)) as z:pq=json.loads(z.read('qualification.json'))
    require(pq['comparison_qualified'] and pq['native_audits_pass'] and pq['paired_controls']==16,'prior qualified pair')
    tracks={};quals={};origins={};raw={}
    for key,d in [('gnss',a.gnss),('sparse',a.sparse),('full',a.full)]:
        q=read(d/'native-qualification.json');require(q['native_audit_pass'] and q['gnss_factors']==len(g) and q['enu_registration_ns']==init['delivery_ns'],'native new arm')
        tracks[key]=load(d/key/'enu_world.csv');raw[key]=load(d/key/'propagated.csv');quals[key]=q;origins[key]=gns['origin']
    require(quals['gnss']['map_factors']==0 and quals['sparse']['map_factors']==len(mapmeta['sparse']) and quals['full']['map_factors']==len(mapmeta['full']),'isolated map counts')
    require(tracks['gnss'].keys()==tracks['sparse'].keys()==tracks['full'].keys() and raw['gnss'].keys()==raw['sparse'].keys()==raw['full'].keys(),'paired state timestamps')
    # Common physical coordinate conversion. Old B/C use their physical Seq1 map ENU transform; new A/D/E use query's independent receiver origin.
    for key,d in old.items():
        q=read(d/'native-qualification.json');geo=read(d/'georef.json');require(q['native_audit_pass'] and q==pq['map_only' if key=='clean' else 'joint'],'prior native result')
        T=np.array(geo['T_enu_map']);p=load(d/key/'map_world.csv');rot=Rotation.from_matrix(T[:3,:3]);tt=np.array(list(p.values()));et=np.column_stack((rot.apply(tt[:,:3])+T[:3,3],(rot*Rotation.from_quat(tt[:,3:])).as_quat()))
        tracks[key]=dict(zip(p,et));raw[key]=load(d/key/'propagated.csv');quals[key]=q;origins[key]=geo['origin_lat_lon_ellipsoid_h']
    sys.path.insert(0,str(a.official/'eval'));from coords import enu_to_latlon,latlon_to_utm
    controls,ct,truth=ref(a.official/'ground_truth/construction_seq2.csv',prior['seq2_csv_sha256']);rows=[];lever=np.array(prior['base_center_in_imu_m'])
    keys={k:list(v) for k,v in tracks.items()}
    def nearest(t,ts):
        i=bisect.bisect_left(ts,t);return min(ts[max(i-1,0):min(i+1,len(ts))],key=lambda z:abs(z-t))
    for c,t,z in zip(controls,ct,truth):
        if not all(ts[0]<=t<=ts[-1] for ts in keys.values()):continue
        row=dict(point_id=c['point_id'],env=c['env'],phase='before_outage' if t<=s0 else 'outage' if t<s1 else 'after_recovery',stamp_ns=str(t),errors_48p5={},errors_48p22={})
        for k,ts in keys.items():
            n=nearest(t,ts);require(abs(n-t)<=prior['max_timestamp_association_ns'],'checkpoint association');p=tracks[k][n];v=p[:3]+Rotation.from_quat(p[3:]).apply(lever)
            xyz=np.array(latlon_to_utm(*enu_to_latlon(v,*origins[k])))
            for h,field in [(48.5,'errors_48p5'),(48.22,'errors_48p22')]:row[field][k]=(xyz-z-[0,0,h]).tolist()
        rows.append(row)
    require(len(rows)==16,'common controls')
    groups={}
    for h in ('48p5','48p22'):
        groups[h]={}
        for name,pred in [('all',lambda z:True),('indoor',lambda z:z['env']=='indoor'),('outdoor',lambda z:z['env']=='outdoor'),('transition',lambda z:z['env']=='transition'),*((v,lambda z,v=v:z['phase']==v) for v in ('before_outage','outage','after_recovery'))]:
            group=[z for z in rows if pred(z)];groups[h][name]={k:stats(np.array([z['errors_'+h][k] for z in group])) for k in tracks}
    # Before optional maps arrive, A/D/E should be equivalent. No eligibility from query survey.
    firstmap=min(int(mapmeta['full'][0]['delivery_ns']),int(mapmeta['sparse'][0]['delivery_ns']));pre=[t for t in tracks['gnss'] if t<firstmap]
    def rms(k,j,ns):
        p=np.array([tracks[k][n] for n in ns]);q=np.array([tracks[j][n] for n in ns]);return dict(n=len(ns),pos_rms_m=float(np.sqrt(np.mean(np.sum((p[:,:3]-q[:,:3])**2,axis=1)))),angle_rms_deg=float(np.sqrt(np.mean(((Rotation.from_quat(p[:,3:]).inv()*Rotation.from_quat(q[:,3:])).magnitude()*180/np.pi)**2))))
    equivalent={k:rms('gnss',k,pre) for k in ('sparse','full')}
    def steps(p,start,end):
        ts=np.array(list(p),dtype=np.int64);v=np.array(list(p.values()));s=np.linalg.norm(np.diff(v[:,:3],axis=0),axis=1);mask=(ts[1:]>=start)&(ts[1:]<=end);require(np.any(mask),'step window')
        return dict(max_m=float(s[mask].max()),p99_m=float(np.percentile(s[mask],99)),count=int(mask.sum()))
    # At source-time (prior to delayed delivery) actual GNSS antenna innovation, only A/D/E share receiver origin.
    lev=np.array(read(HERE/'a2c0c1-request.json')['antenna_in_imu_m']);innov={}
    for k in ('gnss','sparse','full'):
        es=[]
        for e in g:
            t=int(e['source_ns']);n=nearest(t,keys[k]);require(abs(n-t)<=src['max_imu_tick_ns'],'source-time innovation association');p=tracks[k][n];v=p[:3]+Rotation.from_quat(p[3:]).apply(lev);es.append((t,v-np.array(e['position_m'])))
        first=next(v for t,v in es if t>=s1);after=np.array([v for t,v in es if s1<=t<=s1+5000000000])
        innov[k]=dict(first_recovery_antenna_innovation_m=first.tolist(),first_recovery_norm_m=float(np.linalg.norm(first)),recovery_5s=stats(after))
    q=dict(experiment_id=r['experiment_id'],comparison_qualified=all(v['pos_rms_m']<=.1 and v['angle_rms_deg']<=1 for v in equivalent.values()),paired_controls=len(rows),primary_reference='physical ENU to independent survey UTM, fixed official GNSS 48.5m approximation; 48.22m sensitivity separately; no fit',prior_survey_pair=pq['groups'],motion_initializer=init,prior_map_start_ns=str(next(iter(tracks['joint']))),source_fixed_gap_s=(s1-s0)*1e-9,pre_map_equivalence=equivalent,groups=groups,controls=rows,native=quals,source_time_antenna_innovations=innov,recovery_max_step={k:steps(p,s1,s1+5000000000) for k,p in raw.items()},outage_pairwise_new={k:rms('gnss',k,[t for t in tracks['gnss'] if s0<t<s1]) for k in ('sparse','full')},sparse_selection=mapmeta['selection'],query_truth_used_in_estimator=False,query_truth_fit=False,live_matcher=False,promotion=False)
    write(a.out/'qualification.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('base','map','gnss','sparse','full','official','cache','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    run(p.parse_args())
