"""Density and geometry coverage diagnostic. Historical C is evaluator-only, not truth."""
import argparse,csv,json,math,os,tempfile,zipfile,decimal
from pathlib import Path
import a2b1 as b
from native import read,write,require,digest
s=b.s
REQ=Path(__file__).with_name('a2b1d-request.json')
PRIOR=Path('b1d-private')
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A2-B1-D',b1_run=50785734692,
       b1_compact=dict(id=17432238681,digest='sha256:c8b7b28e7931872f05b256777bd377561accb6c1ade9dab7b24e01c224de0eeb'),
       b1_raw=dict(id=17431987671,digest='sha256:e4871345c1aab791ac90f0de645e976f525a52f310c829c9616cac1e0b3a5161'),
       radii_m=[.25,.5,.75,1.,1.5],voxel_m=.2,historical_max_delta_ns=60000000,promotion=False),'B1-D lock')
    p=b.resolve(read(b.REQ));p.update(r);return p
def recover(p):
    b.recover(p)
    import sys
    sys.path.insert(0,str(b.HERE.parent))
    from map_checkpoint import gh_download
    with tempfile.TemporaryDirectory() as td:
        paths=[]
        for k in ('b1_compact','b1_raw'):
            x=p[k];path=Path(td)/(k+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],x['id'],path,x['digest']);paths.append(path)
        with zipfile.ZipFile(paths[0]) as c,zipfile.ZipFile(paths[1]) as z:
            q=json.loads(s.r5.member(c,'evidence/v2-map-split-a2a/qualification.json'))
            old=json.loads(s.r5.member(c,'evidence/v2-map-split-a2a/resolved-plan.json'))
            require(q['experiment_id']=='V2-P1-07-A2-B1' and q['diagnostic_complete'] and not q['ndt_geometry_screen_pass'] and not q['promotion'],'B1 gate')
            require(all(p[k]==old[k] for k in ('contract_key','map_sha256','semantic_lock_sha256','algorithm_snapshot','duration_s','sample_stride')),'B1 inputs')
            PRIOR.mkdir(mode=0o700);PRIOR.chmod(0o700)
            for n in ('local.txt','packets.txt','imu.stamps','lidar.stamps'):
                (PRIOR/n).write_bytes(s.r5.member(z,'split-private/'+n))
            receipt=json.loads(s.r5.member(c,'evidence/v2-map-split-a2a/packet-source.json'))
            require(digest(PRIOR/'local.txt')==receipt['local_pose_sha256'] and digest(PRIOR/'packets.txt')==receipt['packet_manifest_sha256'],'B1 packet lock')
            write(s.OUT/'prior-b1.json',dict(run=p['b1_run'],compact=p['b1_compact'],raw=p['b1_raw'],qualification=q))
def hashes(root):
    return dict(packet_manifest_sha256=digest(root/'packets.txt'),cloud_sha256={f.name:digest(f) for f in sorted(root.glob('scan-*.pcd'))})
def hash_packets():
    root=Path('split-private')
    write(s.OUT/'packet-source.json',dict(local_pose_sha256=digest(root/'local.txt'),**hashes(root)))
    write(s.OUT/'dense-packet-source.json',hashes(root/'dense'))
def pcd(path):
    import numpy as np
    with path.open('rb') as f:
        header={}
        for _ in range(30):
            k,*v=f.readline().decode().split()
            header[k]=v
            if k=='DATA':break
        require(header['DATA']==['binary'] and header['FIELDS'] in (['x','y','z'],['x','y','z','intensity']),'PCD fields')
        n=len(header['FIELDS']);require(header['SIZE']==['4']*n and header['TYPE']==['F']*n and header['COUNT']==['1']*n,'PCD layout')
        xyz=np.frombuffer(f.read(),dtype='<f4').reshape(-1,n)[:,:3]
        require(len(xyz)==int(header['POINTS'][0]) and np.isfinite(xyz).all(),'PCD invalid')
        return xyz
def voxel(x,d):
    import numpy as np
    _,inv,counts=np.unique(np.floor(x/d).astype(np.int64),axis=0,return_inverse=True,return_counts=True)
    return np.column_stack([np.bincount(inv,weights=x[:,i])/counts for i in range(3)])
def support(tree,xyz,pose,radii):
    import numpy as np
    from scipy.spatial.transform import Rotation
    x=Rotation.from_quat(pose[3:]).apply(xyz)+pose[:3]
    d=tree.query(x,k=1)[0]
    return [float(np.mean(d<=r)) for r in radii]
def evaluator(p):
    import numpy as np
    from scipy.spatial import cKDTree
    root=Path('split-private');dense=root/'dense'
    s.evaluate(p)
    require(hashes(dense)==read(s.OUT/'dense-packet-source.json'),'dense input changed')
    for k in ('imu','lidar'):
        require((root/(k+'.stamps')).read_bytes()==(PRIOR/(k+'.stamps')).read_bytes(),'B1 callback changed')
    loc=s.parse_track(root/'local.txt');old=s.parse_track(PRIOR/'local.txt');common=set(loc)&set(old)
    require(len(common)>=.95*min(len(loc),len(old)),'local overlap')
    rms=math.sqrt(sum(math.dist(loc[n][:3],old[n][:3])**2 for n in common)/len(common))
    ds=s.parse_track(root/'packets.txt',True);de=s.parse_track(dense/'packets.txt',True);shared=sorted(set(ds)&set(de))
    require(len(shared)>=.95*len(ds) and all(n in loc and max(abs(x-y) for x,y in zip(v,loc[n]))<=1e-7 for n,v in de.items()),'dense pose/stamp association')
    require(all(ds[n]==de[n] for n in shared),'dense and ds pose mismatch')
    def files(path):
        return {int(x.split()[1]):path/x.split()[0] for x in (path/'packets.txt').read_text().splitlines()}
    names={'downsampled':files(root),'dense':files(dense)}
    paths={'downsampled':root/'results/gravity.csv','dense':root/'results/gravity_dense.csv'}
    arms={k:b.geom(v,list(ds if k=='downsampled' else de),'gravity') for k,v in paths.items()}
    result={}
    for k,v in paths.items():
        with v.open() as f:result[k]={int(x['stamp_ns']):[float(x[j]) for j in ('x','y','z','qx','qy','qz','qw')] for x in csv.DictReader(f)}
    reference=s.a1.MAP_STORE/'historical_c.tum'
    require(digest(reference)==p['historical_sha256'],'historical pose identity')
    hist={}
    for l in reference.read_text().splitlines():
        a=l.split()
        if len(a)==8 and not l.startswith('#'):hist[int(decimal.Decimal(a[0])*10**9)]=list(map(float,a[1:]))
    ht=np.array(sorted(hist),dtype=np.int64)
    tree=cKDTree(voxel(pcd(s.a1.MAP_PATH),p['voxel_m']))
    radii=p['radii_m'];curves={k:{'fit_downsampled':[],'fit_dense':[],'historical_c':[]} for k in names};count={k:[] for k in names};deltas=[]
    for n in shared:
        i=int(np.searchsorted(ht,n));j=min(range(max(0,i-1),min(len(ht),i+1)),key=lambda j:abs(int(ht[j])-n))
        h=int(ht[j]);ok=abs(h-n)<=p['historical_max_delta_ns']
        if ok:deltas.append(abs(h-n))
        for k in names:
            x=voxel(pcd(names[k][n]),p['voxel_m']);count[k].append(len(x))
            for arm in names:curves[k]['fit_'+arm].append(support(tree,x,result[arm][n],radii))
            if ok:curves[k]['historical_c'].append(support(tree,x,hist[h],radii))
    summary={k:{a:dict(samples=len(v),median=np.median(v,axis=0).tolist() if v else None) for a,v in c.items()} for k,c in curves.items()}
    q=dict(experiment_id=p['experiment_id'],diagnostic_complete=True,paired_local_samples=len(common),paired_local_rms_m=rms,paired_packets=len(shared),arms=arms,voxel_m=p['voxel_m'],radii_m=radii,median_voxel_points={k:float(np.median(v)) for k,v in count.items()},support_curves=summary,historical_matched_packets=len(deltas),historical_max_delta_ms=max(deltas)/1e6 if deltas else None,historical_scope='historical C pose is not truth; numeric timestamp nearest only; never used by matcher; support curve diagnostic not acceptance gate',profile_b_qualified=False,independent_accuracy=False,promotion=False)
    write(s.OUT/'qualification.json',q)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['plan','recover','prepare','expected','hash-packets','evaluate']);x=ap.parse_args()
    p=resolve(read(REQ));s.base.OUT=s.a1.OUT=s.r5.OUT=s.d.OUT=s.OUT
    if x.action=='plan':
        write(s.OUT/'resolved-plan.json',p)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+p['contract_key']+'\nsnapshot='+p['decoder_snapshot']+'\n')
    elif x.action=='recover':recover(p)
    elif x.action=='prepare':s.prepare(p)
    elif x.action=='expected':s.d.expected(p)
    elif x.action=='hash-packets':hash_packets()
    else:evaluator(p)
if __name__=='__main__':main()
