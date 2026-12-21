"""Verify exact prior derived artifacts, isolate startup/holdout, evaluate paired matcher arms."""
import argparse,csv,decimal,json,math,os,shutil,sys,zipfile
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import support as old
from seed_diag import holdout
from native import digest, read, write, require
from yaw_search import rz, wrap
s=old.s;b=old.b
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from map_checkpoint import gh_download
REQ=HERE/'a2b2b-request.json'
BASE='evidence/v2-map-split-a2a/'
ARMS=('prior','bounded','full_yaw')

def prepare(root,out,archives=None):
    r=read(REQ);p=root/'private';p.mkdir(parents=True,mode=0o700);p.chmod(0o700)
    pub=root/'input';pub.mkdir();dense=pub/'packets';dense.mkdir();startup=pub/'startup';startup.mkdir()
    if archives is None:
        for key in ('compact','raw','packets'):
            spec=r[key];gh_download(os.environ['GITHUB_REPOSITORY'],spec['id'],p/(key+'.zip'),spec['digest'])
        paths={k:p/(k+'.zip') for k in ('compact','raw','packets')}
    else:paths={k:archives/str(r[k]['id']) for k in ('compact','raw','packets')};paths={k:v.with_suffix('.zip') for k,v in paths.items()}
    for k,v in paths.items():require('sha256:'+digest(v)==r[k]['digest'],'prior artifact digest '+k)
    def m(z,n,limit=2*1024**2):return s.a1.member(z,n,limit)
    with zipfile.ZipFile(paths['compact']) as c,zipfile.ZipFile(paths['raw']) as z,zipfile.ZipFile(paths['packets']) as d:
        def j(n):return json.loads(m(c,BASE+n))
        plan=j('resolved-plan.json');q=j('qualification.json');receipt=j('dense-packet-source.json')
        require(q['experiment_id']=='V2-P1-07-A2-B2-A' and q['diagnostic_complete'] and not q['seed_search_screen_pass'] and not q['promotion'],'previous qualification')
        require(q['holdout']['baseline_dense']['geometry_accepts']==35 and q['holdout']['search_dense']['geometry_accepts']==52 and q['prior_dense_cloud_hash_matches']==59 and q['prior_b1d_local_rms_m']==0,'prior findings')
        for k,v in {'dataset':'rtk-slam','query_sequence':'construction_seq2','map_sequence':'construction_seq1','contract_key':'346587d2767148ef991520b211aa0b89413064b9226d4ea6cce36656413a2543','map_sha256':'cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5','historical_sha256':'18f82b89fe7c73448c41aa10606a590bc0b7df3a37d397ec08e42cd7fa8bb4bc','algorithm_snapshot':'78fd3702bfae619f37629aa3558969e0f99ea401','semantic_lock_sha256':'52641d44c730e57b795fed69dc075e5ce971626e3377a0218a4c176b1bc44217','duration_s':60,'sample_stride':10}.items():
            require(plan[k]==v,'locked prior '+k)
        require(set(d.namelist())=={'packets.txt',*receipt['cloud_sha256']} and len(d.namelist())==60,'packet membership')
        for n in d.namelist():
            require(n=='packets.txt' or (Path(n).name==n and n.startswith('scan-') and n.endswith('.pcd')),'unsafe packet name')
            (dense/n).write_bytes(m(d,n,128*1024**2))
        require(old.hashes(dense)==receipt,'frozen cloud receipt')
        require((dense/'packets.txt').read_bytes()==m(z,'split-private/dense/packets.txt'),'raw packet manifest')
        (p/'local.txt').write_bytes(m(z,'split-private/local.txt'))
        require(digest(p/'local.txt')==j('packet-source.json')['local_pose_sha256'],'local hash')
        local=s.parse_track(p/'local.txt');track=s.parse_track(dense/'packets.txt',True)
        require(len(track)==59 and all(n in local and max(abs(a-b) for a,b in zip(v,local[n]))<=1e-7 for n,v in track.items()),'exact same-state pose')
        lines=(dense/'packets.txt').read_text().splitlines(keepends=True)
        require([x.split()[0] for x in lines]==sorted(receipt['cloud_sha256']),'packet order')
        prefix=lines[:r['startup_packets']]
        (startup/'packets.txt').write_text(''.join(prefix))
        for line in prefix:shutil.copyfile(dense/line.split()[0],startup/line.split()[0])
        (pub/'prior.txt').write_bytes(m(c,BASE+'seed.txt'))
        (pub/'bounded.txt').write_bytes(m(z,'split-private/results/search-seed.txt'))
        require(digest(pub/'prior.txt')==j('source.json')['seed_sha256']==q['seed_search']['original_seed_sha256'] and digest(pub/'bounded.txt')==q['seed_search']['seed_sha256'],'seed lock')
        for name in ('gravity_dense','search'):(p/(name+'.csv')).write_bytes(m(z,'split-private/results/'+name+'.csv'))
        require(holdout(p/'gravity_dense.csv',5)==q['holdout']['baseline_dense'] and holdout(p/'search.csv',5)==q['holdout']['search_dense'],'previous CSV evidence')
    # Reuse the verified recovery path; old historical C appears only in private path.
    if archives is None:
        from map_checkpoint import unpack_checkpoint, verify_inner
        spec=read(HERE.parent/'map-checkpoint.json');recovery=p/'map-recovery';recovery.mkdir()
        try:
            cp=p/'checkpoint.zip';gh_download(os.environ['GITHUB_REPOSITORY'],plan['recovery_artifact_id'],cp,plan['recovery_artifact_digest'])
            unpack_checkpoint(cp,spec,recovery)
        except (OSError,ValueError,KeyError,zipfile.BadZipFile,__import__('subprocess').CalledProcessError):
            for a in spec['artifacts']:
                if a['id'] in (17066024061,17070950824):
                    f=recovery/f"artifact-{a['id']}.zip";gh_download(os.environ['GITHUB_REPOSITORY'],a['id'],f,a['digest']);verify_inner(f.read_bytes(),a)
    else:recovery=archives.parent/'v207work/test-recovery'
    cloud,cfg,hist,manifest=s.a1.read_map_products(plan,recovery)
    (pub/'map.pcd').write_bytes(cloud);(p/'historical.tum').write_bytes(hist)
    require(digest(p/'historical.tum')==plan['historical_sha256'],'historical lock')
    lock=dict(dense_receipt=receipt,startup_receipt=old.hashes(startup),map_sha256=plan['map_sha256'],historical_sha256=plan['historical_sha256'],prior_seed_sha256=digest(pub/'prior.txt'),bounded_seed_sha256=digest(pub/'bounded.txt'),local_pose_sha256=digest(p/'local.txt'),matcher_source_sha256=digest(HERE/'map_match_b1.cpp'),prior_run=r['previous_run'],prior_holdout=q['holdout'])
    require(lock['matcher_source_sha256']=='9cbaca65a3442be23b1410155ba8718716ad68b045afc93c1c8228d4d8eba17c','matcher source changed')
    write(out/'prior-input-lock.json',lock);write(out/'map_manifest.json',manifest);write(out/'resolved-plan.json',{**plan,**r,'replay_reused':True,'hf_launched':False,'gnss_replayed':False})
    write(out/'dense-packet-source.json',receipt)

def fixed_and_historical(root,yawseed,out):
    pub=root/'input';dense=pub/'packets'
    track=s.parse_track(dense/'packets.txt',True);stamps=list(track)
    prior=list(map(float,yawseed.read_text().split()))
    first=np.array(track[stamps[0]][:3]);first_r=Rotation.from_quat(track[stamps[0]][3:]).as_matrix()
    local_yaw=math.degrees(math.atan2(first_r[1,0],first_r[0,0]))
    rot=rz(prior[5]-local_yaw);trans=np.array(prior[:3])-rot.apply(first)
    hist={}
    for line in (root/'private/historical.tum').read_text().splitlines():
        v=line.split()
        if len(v)==8 and not line.startswith('#'):hist[int(decimal.Decimal(v[0])*10**9)]=list(map(float,v[1:]))
    ht=np.array(sorted(hist),dtype=np.int64);tree=cKDTree(old.voxel(old.pcd(pub/'map.pcd'),.2))
    names=[l.split()[0] for l in (dense/'packets.txt').read_text().splitlines()];rows=[]
    for i,(t,v) in enumerate(track.items()):
        x=old.voxel(old.pcd(dense/names[i]),.2)
        pose=[*list(rot.apply(v[:3])+trans),*list((rot*Rotation.from_quat(v[3:])).as_quat())]
        fixed=old.support(tree,x,pose,[.25,.5])
        k=int(np.searchsorted(ht,t));j=min(range(max(0,k-1),min(len(ht),k+1)),key=lambda j:abs(int(ht[j])-t))
        h=hist[int(ht[j])] if abs(int(ht[j])-t)<=60000000 else None
        historical=old.support(tree,x,h,[.25,.5]) if h else [None,None]
        yaw=None
        if h:
            mat=(Rotation.from_quat(h[3:])*Rotation.from_quat(v[3:]).inv()).as_matrix()
            yaw=math.degrees(math.atan2(mat[1,0],mat[0,0]))
        rows.append(dict(index=i,stamp_ns=t,local_displacement_m=math.dist(v[:3],first),fixed_support_0p25=fixed[0],fixed_support_0p5=fixed[1],historical_support_0p25=historical[0],historical_support_0p5=historical[1],historical_map_odom_yaw_deg=yaw))
    with (out/'fixed-historical-support.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    def med(a,k):
        v=[x[k] for x in a if x[k] is not None]
        return float(np.median(v)) if v else None
    return {name:dict(packets=len(a),historical_matched=sum(x['historical_support_0p5'] is not None for x in a),**{k:med(a,k) for k in ('fixed_support_0p25','fixed_support_0p5','historical_support_0p5','historical_map_odom_yaw_deg')}) for name,a in [('startup',rows[:5]),('heldout',rows[5:]),('early_heldout',rows[5:30]),('late_heldout',rows[30:])]}

def evaluate(root,out):
    r=read(REQ);pub=root/'input';res=root/'results';lock=read(out/'prior-input-lock.json');search=read(res/'yaw-search.json')
    require(old.hashes(pub/'packets')==lock['dense_receipt'] and old.hashes(pub/'startup')==lock['startup_receipt'],'immutable packet inputs')
    require(digest(pub/'map.pcd')==lock['map_sha256'] and digest(pub/'prior.txt')==lock['prior_seed_sha256'] and digest(pub/'bounded.txt')==lock['bounded_seed_sha256'] and digest(root/'private/historical.tum')==lock['historical_sha256'],'immutable products')
    stamps=list(s.parse_track(pub/'packets/packets.txt',True));n=r['startup_packets']
    require(search['startup_stamps_ns']==stamps[:n] and search['packet_manifest_sha256']==lock['startup_receipt']['packet_manifest_sha256'] and search['seed_sha256']==digest(res/'yaw-seed.txt') and search['map_sha256']==lock['map_sha256'] and search['original_seed_sha256']==lock['prior_seed_sha256'],'startup result identity')
    arms={a:b.geom(res/(a+'.csv'),stamps,'gravity') for a in ARMS}
    held={a:holdout(res/(a+'.csv'),n) for a in ARMS}
    # Prior/bounded are same-run controls; they never influence the full-circle candidate.
    pass_gate=bool(search['startup_screen_pass'] and held['full_yaw']['geometry_fraction']>=r['min_holdout_geometry_fraction'] and held['full_yaw']['geometry_fraction']>held['prior']['geometry_fraction'] and held['full_yaw']['geometry_fraction']>=held['bounded']['geometry_fraction'])
    fixed=fixed_and_historical(root,res/'yaw-seed.txt',out)
    write(out/'yaw-search.json',search)
    write(out/'qualification.json',dict(experiment_id=r['experiment_id'],diagnostic_complete=True,exact_artifact_reuse=True,search=search,arms=arms,holdout=held,fixed_transform_support=fixed,seed_search_screen_pass=pass_gate,profile_b_qualified=False,independent_accuracy=False,promotion=False,historical_scope='evaluator-only historical estimated pose, not truth'))
    print(json.dumps({'holdout':held,'gate':pass_gate,'fixed':fixed},indent=2),flush=True)

def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['prepare','evaluate']);p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--archives',type=Path);x=p.parse_args()
    x.out.mkdir(parents=True,exist_ok=True)
    if x.action=='prepare':prepare(x.root,x.out,x.archives)
    else:evaluate(x.root,x.out)
if __name__=='__main__':main()
