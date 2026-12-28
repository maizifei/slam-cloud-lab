"""E3-B1 immutable geometry-only subset maps. No tape/reference reads."""
import csv,hashlib,json,struct,sys,shutil
from pathlib import Path
import numpy as np

STAGE='E06-B2-E3-B1'
MANIFEST={'D03':'f5592c5fd01eb7326ddeab134ed389e867ed5d14ae046b06836a913da668cfd3','D04':'b3ba74b6ac22ba9d558cef2dcf1d1930ab687706612f1abae41490c880479845'}
LOCKS={'D03':('0934237c00731289ec0102b62ebd200fcd6fa18e7d9fd2811f40ddc107751c1d',336870),'D04':('d80854cdcb6c6cf7bbb57fa69e4ced11770bda6a154253b21781d0e757eace08',1981707)}
PROFILES=('FULL','GRID75','GRID50','GRID25','CORE_ONLY')
TILE=8.0
CORE_RADIUS=8.0

def sha(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def rawsha(a):return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()
def read(path):return json.loads(Path(path).read_text())
def write(path,o):Path(path).write_text(json.dumps(o,indent=2,allow_nan=False)+'\n')
def read_pcd(path):
    with Path(path).open('rb') as f:
        h={}
        for _ in range(40):
            line=f.readline().decode('ascii').strip()
            if not line or line.startswith('#'):continue
            k,*v=line.split();h[k.upper()]=v
            if k.upper()=='DATA':break
        assert h['FIELDS']==['x','y','z'] and h['SIZE']==['4']*3 and h['TYPE']==['F']*3 and h.get('COUNT',['1']*3)==['1']*3 and h['DATA']==['binary']
        n=int(h['POINTS'][0]);assert n==int(h['WIDTH'][0])*int(h['HEIGHT'][0])
        b=f.read();assert len(b)==12*n
    a=np.frombuffer(b,dtype='<f4').reshape(n,3);assert n and np.isfinite(a).all();return a
def write_pcd(path,a):
    assert a.ndim==2 and a.shape[1]==3 and len(a) and a.dtype==np.dtype('<f4') and np.isfinite(a).all()
    n=len(a)
    h=f'# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n'
    with Path(path).open('wb') as f:f.write(h.encode('ascii'));f.write(a.tobytes(order='C'))

def tile_rank(x,y):
    return int.from_bytes(hashlib.blake2b(struct.pack('<qq',int(x),int(y)),digest_size=8,person=b'E06-E3B1').digest(),'little')
def tile_plan(points,seed_xy):
    """Seed-core is all cells intersecting an 8m XY disc; all other cells use fixed nested hash thresholds."""
    p=np.asarray(points);seed=np.asarray(seed_xy,dtype=np.float64)
    assert p.ndim==2 and p.shape[1]==3 and seed.shape==(2,) and np.isfinite(seed).all()
    ids=np.floor(p[:,:2].astype(np.float64)/TILE).astype(np.int64)
    tiles,inv,counts=np.unique(ids,axis=0,return_inverse=True,return_counts=True)
    low=tiles.astype(np.float64)*TILE;high=low+TILE
    d=np.maximum(np.maximum(low-seed,seed-high),0)
    core=np.sum(d*d,axis=1)<=CORE_RADIUS**2
    ranks=[tile_rank(x,y) for x,y in tiles]
    masks={'FULL':np.ones(len(tiles),dtype=bool),'CORE_ONLY':core}
    for frac in (75,50,25):masks['GRID'+str(frac)]=core|np.array([v<(frac*(1<<64))//100 for v in ranks],dtype=bool)
    assert all(np.all(~masks[small]|masks[large]) for small,large in zip(PROFILES[1:],PROFILES))
    return tiles,inv,counts,core,ranks,masks

def prepare(ds,source,seed_file,manifest,out):
    assert ds in MANIFEST and sha(manifest)==MANIFEST[ds]
    m=read(manifest);s=read(seed_file)
    assert m['dataset']==s['dataset']==ds and s['frame']=='map' and s['base_frame']=='livox_frame'
    assert m['map_sha256']==LOCKS[ds][0]==sha(source) and m['seed_sha256']==sha(seed_file)
    points=read_pcd(source);assert len(points)==LOCKS[ds][1]
    return build(points,s['pose_xyzw'][:2],out,source,ds,sha(seed_file),sha(manifest))

def build(points,seed_xy,out,source,ds,seed_sha,manifest_sha):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    tiles,inv,counts,core,ranks,masks=tile_plan(points,seed_xy)
    assert core.any(),'map has no seed-core tile'
    result=dict(stage=STAGE,dataset=ds,source_map_sha256=sha(source),source_points=len(points),source_records_sha256=rawsha(points),source_manifest_sha256=manifest_sha,
                source_seed_sha256=seed_sha,tile_m=TILE,protected_core_radius_m=CORE_RADIUS,seed_xy_m=list(seed_xy),profiles={},formal_accuracy=False,promotion=False,
                policy='map coordinates only plus allowed initial seed XY; no reference trajectory, scan, pose estimates or GT; nested tiles, no voxelization, no coordinate modification')
    witness=out/'tiles.csv'
    with witness.open('w') as f:
        w=csv.writer(f);w.writerow(['ix','iy','points','protected_core','rank_uint64',*PROFILES])
        for i,(x,y) in enumerate(tiles):w.writerow([int(x),int(y),int(counts[i]),int(core[i]),ranks[i],*[int(masks[k][i]) for k in PROFILES]])
    result['tile_witness_sha256']=sha(witness)
    full=len(points)
    for k in PROFILES:
        idx=np.flatnonzero(masks[k][inv]).astype('<u8');a=points[idx]
        assert len(a)>0
        folder=out/k;folder.mkdir(exist_ok=True);path=folder/'map.pcd'
        if k=='FULL':shutil.copyfile(source,path)
        else:write_pcd(path,a)
        assert np.array_equal(read_pcd(path),a) and rawsha(read_pcd(path))==rawsha(a)
        path.chmod(0o444)
        result['profiles'][k]=dict(map_sha256=sha(path),points=len(a),point_fraction=len(a)/full,tiles=int(masks[k].sum()),source_tiles=len(tiles),tile_fraction=float(masks[k].mean()),
                                   protected_core_tiles=int(core.sum()),indices_sha256=rawsha(idx),records_sha256=rawsha(a),bounds_min=a.min(0).tolist(),bounds_max=a.max(0).tolist(),
                                   distinct_from_full=len(a)!=full)
    assert result['profiles']['FULL']['map_sha256']==sha(source)
    write(out/'map-profiles.json',result)
    return result

def verify(ds,source,seed_file,manifest,variants):
    """Independent consumer validates exact original-point subset, tile witness and lock before coverage or native conversion."""
    v=Path(variants);m=read(manifest);s=read(seed_file);r=read(v/'map-profiles.json')
    assert ds in LOCKS and sha(manifest)==MANIFEST[ds] and m['dataset']==s['dataset']==r['dataset']==ds
    assert s['frame']=='map' and s['base_frame']=='livox_frame'
    assert sha(source)==m['map_sha256']==r['source_map_sha256']==LOCKS[ds][0] and sha(seed_file)==r['source_seed_sha256']==m['seed_sha256']
    assert r['source_manifest_sha256']==sha(manifest) and r['stage']==STAGE and r['seed_xy_m']==s['pose_xyzw'][:2]
    assert (r['tile_m'],r['protected_core_radius_m'])==(TILE,CORE_RADIUS) and not r['formal_accuracy'] and not r['promotion']
    a=read_pcd(source);assert len(a)==LOCKS[ds][1]==r['source_points'] and rawsha(a)==r['source_records_sha256']
    tiles,inv,counts,core,ranks,masks=tile_plan(a,s['pose_xyzw'][:2])
    assert sha(v/'tiles.csv')==r['tile_witness_sha256']
    with (v/'tiles.csv').open() as f:rows=list(csv.DictReader(f))
    assert len(rows)==len(tiles)
    for i,x in enumerate(rows):
        assert tuple(map(int,(x['ix'],x['iy'],x['points'],x['protected_core'],x['rank_uint64'])))==(int(tiles[i,0]),int(tiles[i,1]),int(counts[i]),int(core[i]),ranks[i])
        assert all(int(x[k])==int(masks[k][i]) for k in PROFILES)
    maps={}
    for k in PROFILES:
        q=v/k/'map.pcd';x=r['profiles'][k];b=read_pcd(q);idx=np.flatnonzero(masks[k][inv]).astype('<u8')
        assert sha(q)==x['map_sha256'] and len(b)==len(idx)==x['points'] and rawsha(idx)==x['indices_sha256']
        assert np.array_equal(b,a[idx]) and rawsha(b)==x['records_sha256'] and x['tiles']==int(masks[k].sum())
        maps[k]=b
    return r,maps

if __name__=='__main__':
    prepare(sys.argv[1],*map(Path,sys.argv[2:]))
