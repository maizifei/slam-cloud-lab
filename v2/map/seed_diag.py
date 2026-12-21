"""Paired seed-search experiment, with evaluator-only prior and holdout."""
import argparse,csv,json,math,os,sys,tempfile,zipfile
from pathlib import Path
import support as old
from native import read,write,require,digest
s=old.s;b=old.b
HERE=Path(__file__).resolve().parent
REQ=HERE/'a2b2a-request.json'
PRIVATE=Path('b2a-private')
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A2-B2-A',b1d_run=50799315232,
        b1d_compact=dict(id=17438667785,digest='sha256:96f316e516a582ee243a3abfc55a15326538118fbbf550b9b40c423a4cd0fdf9'),
        b1d_raw=dict(id=17439245759,digest='sha256:0f5d14d2aa5ffaddb417a700cfc082a067ff45d92ff8aed75e0f1154af84c1bf'),
        startup_packets=5,coarse_grid=dict(xy_m=[-2,-1,0,1,2],z_m=[-1,-.5,0,.5,1],yaw_deg=[-15,-10,-5,0,5,10,15]),
        fine_grid=dict(xy_m=[-.5,-.25,0,.25,.5],z_m=[-.25,0,.25],yaw_deg=[-2.5,0,2.5]),refine_basins=3,source_voxel_m=.4,target_voxel_m=.2,min_distinct_translation_m=1.,min_distinct_yaw_deg=10.,min_startup_support=.6,min_distinct_margin=.03,min_holdout_geometry_fraction=.8,promotion=False),'B2-A lock')
    p=old.resolve(read(old.REQ));p.update(r);return p
def recover(p):
    old.recover(p)
    sys.path.insert(0,str(HERE.parent))
    from map_checkpoint import gh_download
    with tempfile.TemporaryDirectory() as td:
        paths=[]
        for k in ('b1d_compact','b1d_raw'):
            x=p[k];f=Path(td)/(k+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],x['id'],f,x['digest']);paths.append(f)
        with zipfile.ZipFile(paths[0]) as c,zipfile.ZipFile(paths[1]) as z:
            base='evidence/v2-map-split-a2a/'
            def j(n):return json.loads(s.r5.member(c,base+n))
            q=j('qualification.json');r=j('resolved-plan.json')
            require(q['experiment_id']=='V2-P1-07-A2-B1-D' and q['diagnostic_complete'] and not q['promotion'] and q['arms']['dense']['accepted']==34 and q['arms']['downsampled']['accepted']==2,'B1-D gate')
            require(all(p[k]==r[k] for k in ('contract_key','map_sha256','semantic_lock_sha256','algorithm_snapshot','duration_s','sample_stride')),'B1-D conditions')
            PRIVATE.mkdir(mode=0o700);PRIVATE.chmod(0o700)
            for n in ('local.txt','imu.stamps','lidar.stamps','dense/packets.txt'):
                (PRIVATE/Path(n).name).write_bytes(s.r5.member(z,'split-private/'+n))
            dense=j('dense-packet-source.json')
            require(digest(PRIVATE/'packets.txt')==dense['packet_manifest_sha256'] and digest(PRIVATE/'local.txt')==j('packet-source.json')['local_pose_sha256'],'prior packet lock')
            write(s.OUT/'prior-b1d.json',dict(run=p['b1d_run'],compact=p['b1d_compact'],raw=p['b1d_raw'],qualification=q,dense_receipt=dense))
def holdout(path,n):
    with path.open() as f:rows=list(csv.DictReader(f))[n:]
    good=[r['accepted']=='1' and int(r['plane_count'])>=100 and float(r['plane_ratio'])>=.001 for r in rows]
    streak=best=0
    for g in good:
        streak=streak+1 if g else 0;best=max(best,streak)
    return dict(packets=len(rows),geometry_accepts=sum(good),geometry_fraction=sum(good)/len(rows),longest_accept_streak=best,median_overlap=b.stats([float(r['overlap']) for r in rows])['median'],fit_ms=b.stats([float(r['fit_ms']) for r in rows]))
def evaluate(p):
    import numpy as np
    from scipy.spatial import cKDTree
    old.evaluator(p)
    root=Path('split-private');dense=root/'dense';res=root/'results'
    for k in ('imu','lidar'):require((root/(k+'.stamps')).read_bytes()==(PRIVATE/(k+'.stamps')).read_bytes(),'B1-D callbacks')
    loc=s.parse_track(root/'local.txt');prev=s.parse_track(PRIVATE/'local.txt');common=set(loc)&set(prev)
    require(len(common)>=.95*min(len(loc),len(prev)),'B1-D local stamps')
    rms=math.sqrt(sum(math.dist(loc[t][:3],prev[t][:3])**2 for t in common)/len(common))
    receipt=read(s.OUT/'dense-packet-source.json');prior=read(s.OUT/'prior-b1d.json')['dense_receipt'];require(receipt==old.hashes(dense),'dense immutable')
    search=read(res/'seed-search.json');ds=s.parse_track(dense/'packets.txt',True);stamps=list(ds);n=p['startup_packets']
    require(search['startup_stamps_ns']==stamps[:n] and search['packet_manifest_sha256']==receipt['packet_manifest_sha256'] and search['seed_sha256']==digest(res/'search-seed.txt') and search['original_seed_sha256']==digest(s.OUT/'seed.txt') and search['map_sha256']==p['map_sha256'],'search lock')
    a=b.geom(res/'search.csv',stamps,'gravity')
    baseline=holdout(res/'gravity_dense.csv',n);candidate=holdout(res/'search.csv',n)
    # Historical C is evaluator-only: identical time association and fixed support metric, no seed feedback.
    import decimal
    hist={}
    for line in (s.a1.MAP_STORE/'historical_c.tum').read_text().splitlines():
        v=line.split()
        if len(v)==8 and not line.startswith('#'):hist[int(decimal.Decimal(v[0])*10**9)]=list(map(float,v[1:]))
    ht=np.array(sorted(hist),dtype=np.int64);tree=cKDTree(old.voxel(old.pcd(s.a1.MAP_PATH),p['voxel_m']))
    names={int(v[1]):dense/v[0] for v in [l.split() for l in (dense/'packets.txt').read_text().splitlines()]}
    with (res/'search.csv').open() as f:poses={int(r['stamp_ns']):[float(r[k]) for k in ('x','y','z','qx','qy','qz','qw')] for r in csv.DictReader(f)}
    curves=[];historical=[]
    for t in stamps[n:]:
        x=old.voxel(old.pcd(names[t]),p['voxel_m']);curves.append(old.support(tree,x,poses[t],p['radii_m']))
        i=int(np.searchsorted(ht,t));j=min(range(max(0,i-1),min(len(ht),i+1)),key=lambda j:abs(int(ht[j])-t))
        if abs(int(ht[j])-t)<=p['historical_max_delta_ns']:historical.append(old.support(tree,x,hist[int(ht[j])],p['radii_m']))
    screen=bool(search['startup_screen_pass'] and candidate['geometry_fraction']>=p['min_holdout_geometry_fraction'] and candidate['geometry_fraction']>baseline['geometry_fraction'])
    q=read(s.OUT/'qualification.json');q.update(seed_search=search,seed_search_arm=a,holdout=dict(baseline_dense=baseline,search_dense=candidate),holdout_search_support_median=np.median(curves,axis=0).tolist(),heldout_historical_support_median=np.median(historical,axis=0).tolist() if historical else None,heldout_historical_matched=len(historical),prior_b1d_local_samples=len(common),prior_b1d_local_rms_m=rms,prior_dense_cloud_hash_matches=sum(prior['cloud_sha256'].get(k)==v for k,v in receipt['cloud_sha256'].items()),seed_search_screen_pass=screen,profile_b_qualified=False,promotion=False)
    write(s.OUT/'seed-search.json',search);write(s.OUT/'qualification.json',q)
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
    elif x.action=='hash-packets':old.hash_packets()
    else:evaluate(p)
if __name__=='__main__':main()
