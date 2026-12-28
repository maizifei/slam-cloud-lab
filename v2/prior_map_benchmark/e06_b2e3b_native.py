"""Map-only immutable D04 variant admission and native conversion round-trip gates."""
import json,os,shutil,sys
from pathlib import Path
import numpy as np
from e06_b2e3b_map import PROFILES,LOCKS,MANIFEST,sha,read,write,read_pcd,rawsha,tile_plan
from e06_b2d_geometry import snapshot

STAGE='E06-B2-E3-B2'
MAP_LOCK='cbfca4d2ab51fc5a2281ddde73ce0f5fceeec3a52f6dbac98a9eb8113fdd734e'

def admit(variants,profile):
    v=Path(variants);assert profile in PROFILES
    f=v/'map-profiles.json';assert sha(f)==MAP_LOCK
    r=read(f);assert r['dataset']=='D04' and r['source_manifest_sha256']==MANIFEST['D04'] and not r['formal_accuracy'] and not r['promotion']
    a=v/'FULL/map.pcd';assert sha(a)==r['source_map_sha256']==LOCKS['D04'][0]
    points=read_pcd(a);assert len(points)==r['source_points']==LOCKS['D04'][1] and rawsha(points)==r['source_records_sha256']
    tiles,inv,counts,core,ranks,masks=tile_plan(points,r['seed_xy_m'])
    assert sha(v/'tiles.csv')==r['tile_witness_sha256']
    idx=np.flatnonzero(masks[profile][inv]).astype('<u8')
    p=v/profile/'map.pcd';info=r['profiles'][profile];b=read_pcd(p)
    assert sha(p)==info['map_sha256'] and len(b)==info['points']==len(idx)
    assert rawsha(idx)==info['indices_sha256'] and rawsha(b)==info['records_sha256'] and np.array_equal(b,points[idx])
    if profile!='FULL':assert info['distinct_from_full']
    return p,dict(stage=STAGE,dataset='D04',profile=profile,map_profiles_sha256=MAP_LOCK,source_map_sha256=r['source_map_sha256'],source_manifest_sha256=r['source_manifest_sha256'],source_seed_sha256=r['source_seed_sha256'],selected_map_sha256=info['map_sha256'],points=info['points'],records_sha256=info['records_sha256'],reference_access=False,formal_accuracy=False,promotion=False)

def runtime_map(ds,runtime,out):
    profile=os.environ.get('E06_MAP_PROFILE','')
    if not profile:return runtime/'map.pcd',None
    assert ds=='D04' and os.environ.get('E06_SEED_PROFILE')=='EXACT' and os.environ.get('E06_SCAN_MASK_PROFILE')=='CONTROL' and not os.environ.get('E06_SCAN_GAP_PROFILE')
    p,r=admit(Path(os.environ['E06_MAP_VARIANTS']),profile)
    assert sha(runtime/'map.pcd')==r['source_map_sha256'] and sha(runtime/'manifest.json')==r['source_manifest_sha256'] and sha(runtime/'seed.json')==r['source_seed_sha256']
    p.chmod(0o444);write(out/'map-variant.json',r)
    return p,r

def prepare(v,profile,work,ev,method):
    p,r=admit(v,profile)
    work.mkdir(parents=True,exist_ok=True);ev.mkdir(parents=True,exist_ok=True)
    dst=work/'map.pcd';shutil.copyfile(p,dst);dst.chmod(0o444)
    assert sha(dst)==r['selected_map_sha256']
    if method=='S4':np.savetxt(work/'xyz.txt',read_pcd(dst),fmt='%.9g')
    write(ev/'map-variant.json',r)

def verify(method,work,ev,roundtrip):
    from e06_b2d_geometry import pcd
    r=read(ev/'map-variant.json');assert r['stage']==STAGE and r['map_profiles_sha256']==MAP_LOCK and not r['reference_access']
    src=work/'map.pcd';assert sha(src)==r['selected_map_sha256']
    a=read_pcd(src);assert len(a)==r['points'] and rawsha(a)==r['records_sha256']
    before=read(ev/'before.json');native=ev/'native';assert snapshot(native)==before
    if method=='S5':
        # Reuse D1-R1 tile-order proof, only change admission from full-map lock to exact variant.
        from e06_b2d1r1_geometry import verify as glim_verify
        result=glim_verify('D04',src,native,roundtrip,ev/'before.json',ev/'receipt.json',admitted_points=a)
    else:
        assert method=='S4'
        try:b=np.loadtxt(roundtrip,comments='#',dtype=np.float64,ndmin=2)
        except ValueError:
            header=next(l for l in roundtrip.read_text().splitlines() if l.strip() and not l.startswith('#'))
            assert header.lower().strip().replace(',',' ').split()==['x','y','z']
            b=np.loadtxt(roundtrip,comments='#',skiprows=1,dtype=np.float64,ndmin=2)
        assert a.shape==b.shape and np.isfinite(b).all()
        ia=np.lexsort((a[:,2],a[:,1],a[:,0]));bf=b.astype(np.float32);ib=np.lexsort((bf[:,2],bf[:,1],bf[:,0]))
        sorted_max=float(np.max(np.abs(a[ia].astype(np.float64)-b[ib])))
        direct=float(np.max(np.abs(a.astype(np.float64)-b)))
        maximum=min(sorted_max,direct)
        result=dict(dataset='D04',source_sha256=sha(src),points=len(a),roundtrip_sha256=sha(roundtrip),native_files=before,
                    native_immutable=snapshot(native)==before,maximum_absolute_component_error_m=maximum,comparison='native original order' if direct<sorted_max else 'lexicographic multiset',
                    threshold_m=1e-4,geometry_pass=maximum<=1e-4 and snapshot(native)==before,localization_tested=False)
    result.update(stage=STAGE,method=method,map_variant=r,reference_access=False,formal_accuracy=False,promotion=False)
    write(ev/'receipt.json',result)
    assert result['geometry_pass']

if __name__=='__main__':
    action,*args=sys.argv[1:]
    if action=='prepare':
        v,p,w,e,m=args;prepare(Path(v),p,Path(w),Path(e),m)
    elif action=='snapshot':write(Path(args[1]),snapshot(Path(args[0])))
    elif action=='verify':verify(args[0],*map(Path,args[1:]))
    else:raise ValueError(action)
