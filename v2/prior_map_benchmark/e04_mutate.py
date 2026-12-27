"""Freeze only deterministic derived geometry. Mapping/query references are evaluator inputs."""
from pathlib import Path
import os,sys,json,struct,math,shutil
import numpy as np
from prepare import HERE,read,digest,pose
from controlled import write_pcd
SPEC=read(HERE/'e04-request.json')
G=SPEC['geometry']
def xyz(path):
    # Both source variants are little-endian binary PCD (XYZ or XYZI float32).
    with path.open('rb') as f:
        h={}
        while True:
            l=f.readline()
            assert l and len(l)<4096
            l=l.decode().strip()
            if not l or l.startswith('#'):continue
            v=l.split();h[v[0]]=v[1:]
            if v[0]=='DATA':break
        data=f.read()
    assert h['DATA']==['binary'] and h['FIELDS'][:3]==['x','y','z'] and all(i=='F' for i in h['TYPE']) and all(i=='4' for i in h['SIZE']) and all(i=='1' for i in h['COUNT'])
    a=np.frombuffer(data,dtype='<f4').reshape(-1,len(h['FIELDS']))
    assert len(a)==int(h['POINTS'][0])
    p=np.ascontiguousarray(a[:,:3]);assert len(p)>=50 and np.isfinite(p).all(), (path, len(p))
    return p
def source(root,ds):
    lock=read(root/'fixture/lock.json');ref=read(root/'reference/reference.json')
    assert lock['dataset']==ds and len(lock['frames'])==len(ref)==32
    assert digest(root/'fixture/map.pcd')==lock['map_sha256']
    for v in lock['frames']:assert digest(root/'fixture'/v['scan'])==v['sha256']
    assert [r['rank'] for r in lock['frames']]==list(range(32))
    return lock,ref
def generate(root,ds,out):
    lock,ref=source(root,ds)
    out.mkdir(parents=True,exist_ok=True)
    base=root/'fixture'
    m=xyz(base/'map.pcd')
    center=np.median(np.array(list(ref.values()))[:,:3],axis=0)
    low=m.min(axis=0);high=m.max(axis=0)
    maxrange=max(float(np.linalg.norm(xyz(base/f['scan']),axis=1).max()) for f in lock['frames'])
    # Every point in the translated target is separated in x from every initial query support.
    max_seed=max(x[0] for x in ref.values())
    dist=math.ceil(max_seed+maxrange+G['no_overlap_margin_m']-float(low[0]))
    assert float(low[0])+dist-max_seed-maxrange>=G['no_overlap_margin_m']-.0001
    axis=int(np.argmax(high[:2]-low[:2]))
    sign=1 if center[axis]<(float(low[axis])+float(high[axis]))/2 else -1
    # Deterministic partition. Tile is chosen by position only, not matching results.
    n=int(len(m)*G['wrong_tile_fraction'])
    idx=np.argsort(sign*m[:,axis],kind='stable')
    wrong=m[idx[-n:]]
    rem=int(len(m)*G['changed_removed_fraction'])
    changed=m[idx[rem:]]
    maps={'clean':base/'map.pcd'}
    variants={'wrong_tile':wrong,'no_overlap':m+np.array([dist,0,0],dtype=np.float32),
              'shifted':m+np.array(G['stale_shift_m'],dtype=np.float32),'alias_floor':m+np.array(G['floor_shift_m'],dtype=np.float32),
              'alias_repeat':m+np.array(G['repeat_shift_m'],dtype=np.float32),'changed':changed}
    map_data={'clean':dict(sha256=lock['map_sha256'],points=len(m))}
    for k,p in variants.items():
        target=out/(k+'.pcd');write_pcd(target,p);maps[k]=target
        map_data[k]=dict(sha256=digest(target),points=len(p))
    dynamic={};dyn_paths={}
    for r in lock['frames']:
        p=xyz(base/r['scan'])
        extra=p[::4]+np.array(G['clutter_shift_m'],dtype=np.float32)
        f=out/('dyn-'+r['scan']);write_pcd(f,np.vstack((p,extra)))
        dyn_paths[r['ns']]=f;dynamic[r['ns']]=dict(sha256=digest(f),original=len(p),added=len(extra))
    # Freeze input and mutation invariants, no poses or result scores in the manifest.
    manifest=dict(dataset=ds,plan_sha256=digest(HERE/'e04-request.json'),fixture_lock_sha256=digest(base/'lock.json'),
      reference_sha256=digest(root/'reference/reference.json'),map_sha256=lock['map_sha256'],map_variants=map_data,
      dynamic_scans=dynamic,native_cases=[c['id'] for c in SPEC['cases']],ns=[v['ns'] for v in lock['frames']],
      wrong_tile_axis=axis,wrong_tile_sign=sign,changed_removed_points=rem,no_overlap_x_shift_m=dist,no_overlap_seed_clearance_m=round(float(low[0])+dist-max_seed-maxrange,6),
      data_scope='simulated map/content faults; physically unambiguous no_overlap only',promotion=False,formal_accuracy=False)
    return manifest,maps,dyn_paths,lock,ref
def freeze(ds,root,out):
    out.mkdir(parents=True,exist_ok=True)
    tmp=out/'mutations';manifest,*_=generate(root,ds,tmp)
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    shutil.rmtree(tmp)
    print(ds,'frozen',len(manifest['ns']),len(manifest['native_cases']),manifest['map_sha256'],flush=True)
if __name__=='__main__':freeze(sys.argv[1],*map(Path,sys.argv[2:]))
