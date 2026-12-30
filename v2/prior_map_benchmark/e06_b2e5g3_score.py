"""Full paired S3 scorer. No extrapolation, original B2-A center, fixed postseed reference set."""
import json,sys,csv
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation,Slerp
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5f1_diagnose import cls,align
from e06_b2e5b_runtime import CATALOG_SHA

def load_native(path):
    arr=[json.loads(line) for line in (path/'imu-odom.jsonl').read_text().splitlines()]
    first={}
    for x in arr:
        if x['pose'] is not None and x['frame']=='world' and x['stamp_ns']>0 and valid(x['pose']):first.setdefault(x['stamp_ns'],x)
    return np.array(sorted(first),dtype=np.int64),first

def interp(t,series,ext):
    ts,src=series;i=int(np.searchsorted(ts,t))
    if i<len(ts) and ts[i]==t:p=np.array(src[t]['pose']);gap=0;recv=src[t]['recv_mono_ns']
    elif i==0 or i==len(ts) or int(ts[i]-ts[i-1])>20_000_000:return None
    else:
        lo,hi=map(int,ts[i-1:i+1]);gap=hi-lo;w=(t-lo)/gap;a,b=src[lo],src[hi];p0,p1=np.array(a['pose']),np.array(b['pose']);q=Slerp([0.,1.],Rotation.from_quat([p0[3:],p1[3:]]))([w]).as_quat()[0]
        p=np.r_[(1-w)*p0[:3]+w*p1[:3],q];recv=max(a['recv_mono_ns'],b['recv_mono_ns'])
    r=Rotation.from_quat(p[3:]);return p[:3]+r.apply(ext[:3]),r*Rotation.from_matrix(ext[3:].reshape(3,3)),recv,gap

def main(lio,mp,ev,out):
    out.mkdir(parents=True,exist_ok=True);a=read(lio/'receipt.json');b=read(mp/'receipt.json');m=read(ev/'manifest.json')
    assert sha(ev/'manifest.json')==CATALOG_SHA['D04'] and sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    assert a['mode']=='LIO' and b['mode']=='MAP' and a['dataset']==b['dataset']=='D04'
    for d,r in [(lio,a),(mp,b)]:
        x=read(d/'paired-runtime-manifest.json');assert x['catalog_sha256']==CATALOG_SHA['D04'] and x['map_sha256']==m['map_sha256'] and x['seed_sha256']==m['seed_sha256'] and sha(d/'paired-runtime-manifest.json')==r['manifest_sha256']
        assert not r['reference_access'] and r['tape_sha256']==x['tape_sha256']
    assert read(lio/'paired-runtime-manifest.json')==read(mp/'paired-runtime-manifest.json') and a['seed_stamp_ns']==b['seed_stamp_ns'] and b['map_unchanged'] and not a['map_access'] and not a['seed_access'] and a['upstream_config_sha256']==b['upstream_config_sha256']
    pa=yaml.safe_load((lio/'params.yaml').read_text())['/**']['ros__parameters'];pb=yaml.safe_load((mp/'params.yaml').read_text())['/**']['ros__parameters'];ext=np.array(pa['lio.extrinsic.lidar_imu']);assert np.array_equal(ext,pb['lio.extrinsic.lidar_imu'])
    assert {k:v for k,v in pa.items() if k not in ('lio.map.save_map_dir','lio.relocation.init_pose')}=={k:v for k,v in pb.items() if k not in ('lio.map.save_map_dir','lio.relocation.init_pose')}
    assert not pa['lio.relocation.update_map'] and not pb['lio.relocation.update_map'] and not pa['lio.map.save_map'] and not pb['lio.map.save_map']
    aa,bb=load_native(lio),load_native(mp);seed=a['seed_stamp_ns']
    ref={int(v['stamp_ns']):np.array([float(v[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for v in rows(ev/'reference.csv')}
    epochs=sorted(set(ref)&{int(v['stamp_ns']) for v in rows(ev/'clouds.csv') if int(v['stamp_ns'])>seed});assert len(epochs)==5119
    def extract(s):
        z={}
        for t in epochs:
            q=interp(t,s,ext)
            if q is not None:
                p,r,_,_=q;v=np.r_[p,r.as_quat()]
                if valid(v):z[t]=v
        return z
    av,bv=extract(aa),extract(bb);common=sorted(set(av)&set(bv));anchor=common[0] if common else None
    # Single fixed first common epoch gauge as B2-A, not a runtime initialization or fit.
    av={t:align(ref[anchor],av[anchor],v) for t,v in av.items() if t>=anchor} if anchor is not None else {}
    def errs(q):
        x={t:error(v,ref[t]) for t,v in q.items()}
        for e in x.values():e['class']=cls(e)
        return x
    le,me=errs(av),errs(bv)
    transport=a['complete'] and b['complete'] and a['counts']==b['counts']==a['expected_counts']==b['expected_counts'] and a['stream_sha256']==b['stream_sha256']
    if transport:assert a['stream_sha256']=='4cf2255f5577349c4619acfa9f5f92812c78bcee45c7fdad0c2fc3503844f219' and a['counts']=={'/livox/lidar':5196,'/livox/imu':135602} and (lio/'cloud-sends.csv').is_file() and [(v['stamp_ns'],v['bag_ns']) for v in rows(lio/'cloud-sends.csv')]==[(v['stamp_ns'],v['bag_ns']) for v in rows(mp/'cloud-sends.csv')]
    result=dict(stage='E06-B2-E5-G3-R1',native_manifest_byte_sha={'LIO':a['manifest_sha256'],'MAP':b['manifest_sha256']},native_manifest_semantic_equal=True,dataset='D04',expected=len(epochs),common=len(common),anchor_stamp_ns=anchor,transport_gate=bool(transport),native_smoke={'LIO':a.get('smoke_pass',False),'MAP':b.get('smoke_pass',False)},lio_single_common_anchor=summarize(le,epochs),map_absolute=summarize(me,epochs),common_lio=summarize(le,common),common_map=summarize(me,common),windows=[dict(**w,lio=summarize(le,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']]),map=summarize(me,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']])) for w in read(ev/'windows.json')],receipts={'LIO':sha(lio/'receipt.json'),'MAP':sha(mp/'receipt.json')},resources={k:{z:r.get(z) for z in ('cpu_s','rss_hwm_kib','playback_wall_s')} for k,r in [('LIO',a),('MAP',b)]},qualification='Same postseed CustomMsg/IMU input; MAP native constructor XYZ/yaw + gravity; nominal T_imu_lidar; evaluator Slerp <=20ms bracket, no extrapolation; LIO one first common reference gauge (not seed absolute or runtime); full expected denominator incl missed initialization. Interpolation is evaluator-only and not real-time availability.',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','lio_class','lio_xyz_m','lio_angle_deg','map_class','map_xyz_m','map_angle_deg'])
        for t in epochs:w.writerow([t,*[v for z in (le,me) for v in [z.get(t,{}).get('class','missing'),z.get(t,{}).get('xyz_m'),z.get(t,{}).get('angle_deg')]]])
    print(result,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
