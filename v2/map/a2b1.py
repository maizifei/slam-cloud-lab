"""Gravity-aware same-scan map matching experiment; no estimator or HF feedback."""
import argparse,csv,json,math,os,sys,tempfile,zipfile
from pathlib import Path
import split_diag as s
from native import read,write,require,digest
HERE=Path(__file__).resolve().parent
REQ=HERE/'a2b1-request.json'
ARMS=('nominal','drop','gravity','accum','ndt','ndt_drop')
PRIVATE=Path('a2b1-prior')
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A2-B1',previous_run=50771119416,
       previous_compact=dict(id=17425059335,digest='sha256:a0079e82387722c94e5f0963cef43d863c50f23d8e34df079abb33f296949a08'),
       previous_raw=dict(id=17426256563,digest='sha256:a4493a3fb7dabd03d7c14357a63be9dcb6443695bacca0d1e3262532e5f0c683'),
       arms=list(ARMS),duration_s=60,promotion=False,hf_launched=False,gnss_replayed=False),'B1 request lock')
    p=s.resolve(read(s.REQ));p.update(r);return p
def previous(p,compact,raw):
    def get(z,n):return json.loads(s.r5.member(z,n))
    pre='evidence/v2-map-split-a2a/'
    q=get(compact,pre+'evaluation.json');g=get(compact,pre+'gate.json');plan=get(compact,pre+'resolved-plan.json')
    require(q['experiment_id']=='V2-P1-07-A2-A-R' and g['diagnostic_complete'] and not g['candidate_health_screen_pass'] and not g['promotion'] and q['arms']['nominal']['accepted']==0,'prior gate')
    require(all(p[k]==plan[k] for k in ('contract_key','map_sha256','semantic_lock_sha256','algorithm_snapshot','duration_s','sample_stride')),'input provenance')
    PRIVATE.mkdir(mode=0o700);PRIVATE.chmod(0o700)
    for n in ('imu','lidar'):
        v=s.r5.member(raw,'split-private/'+n+'.stamps');(PRIVATE/(n+'.stamps')).write_bytes(v)
    for n in ('local.txt','packets.txt','results/nominal.csv'):
        v=s.r5.member(raw,'split-private/'+n);(PRIVATE/Path(n).name).write_bytes(v)
    require(digest(PRIVATE/'local.txt')==q['packet_source_receipt']['local_pose_sha256'] and digest(PRIVATE/'packets.txt')==q['packet_source_receipt']['packet_manifest_sha256'],'prior pose digests')
    write(s.OUT/'prior-a2a.json',dict(previous_run=p['previous_run'],previous_compact=p['previous_compact'],previous_raw=p['previous_raw'],local=q['local'],arms=q['arms']))
def recover(p):
    sys.path.insert(0,str(HERE.parent))
    from map_checkpoint import gh_download
    with tempfile.TemporaryDirectory() as d:
        paths=[]
        for k in ('previous_compact','previous_raw'):
            x=p[k];path=Path(d)/(k+'.zip')
            gh_download(os.environ['GITHUB_REPOSITORY'],x['id'],path,x['digest']);paths.append(path)
        with zipfile.ZipFile(paths[0]) as c,zipfile.ZipFile(paths[1]) as raw:previous(p,c,raw)
    s.r5.recover(p)
def stats(v):
    require(v and all(math.isfinite(x) for x in v),'invalid stats')
    a=sorted(v);return dict(min=a[0],median=a[len(a)//2],p95=a[int(.95*(len(a)-1))],max=a[-1])
def geom(path,stamps,arm):
    g=s.check_match(path,stamps,arm.endswith('drop'))
    with path.open() as f:rows=list(csv.DictReader(f))
    good=[];measured=[r for r in rows if r['reason']!='forced_missing']
    for i,r in enumerate(rows):
        if arm in ('nominal','drop'):continue
        w=int(r['window_scans']);sp=[float(r['eig'+str(j)]) for j in range(6)];ratio=float(r['plane_ratio'])
        require(0<=w<=3 and all(math.isfinite(v) and v>=0 for v in sp) and sp==sorted(sp) and 0<=ratio<=1,'geometry telemetry')
        if arm=='gravity':require(w==1,'window telemetry')
        if r['reason']=='forced_missing':require(w==0,'missing packet entered history')
        if arm=='ndt_drop' and i==25:require(w==1,'recovery window includes missing history')
        if r['accepted']=='1' and int(r['plane_count'])>=100 and ratio>=.001:good.append(i)
    g['all_match_overlap']=stats([float(r['overlap']) for r in measured]);g['fit_ms']=stats([float(r['fit_ms']) for r in measured])
    g['geometry_screened_accepts']=len(good);g['geometry_screened_fraction']=len(good)/len(rows);g['geometry_post_gap_accepts']=sum(i>=25 for i in good)
    if arm not in ('nominal','drop'):
        g['plane_ratio']=stats([float(r['plane_ratio']) for r in measured]);g['plane_count']=stats([int(r['plane_count']) for r in measured]);g['ndt_converged']=sum(r['ndt_converged']=='1' for r in measured)
    return g
def evaluate(p):
    s.evaluate(p);root=Path('split-private')
    for k in ('lidar','imu'):
        require((root/(k+'.stamps')).read_bytes()==(PRIVATE/(k+'.stamps')).read_bytes(),'prior exact callback prefix differs')
    a=s.parse_track(PRIVATE/'local.txt');b=s.parse_track(root/'local.txt');common=sorted(set(a)&set(b))
    require(len(common)>=int(.95*min(len(a),len(b))),'prior local stamp overlap')
    dist=[math.dist(a[n][:3],b[n][:3]) for n in common]
    stamps=list(s.parse_track(root/'packets.txt',True));arms={k:geom(root/'results'/(k+'.csv'),stamps,k) for k in ARMS}
    health=arms['ndt']['acceptance_fraction']>=.5 and arms['ndt_drop']['post_gap_accepted']>0
    observable=arms['ndt']['geometry_screened_fraction']>=.5 and arms['ndt_drop']['geometry_post_gap_accepts']>0
    q=dict(experiment_id=p['experiment_id'],diagnostic_complete=True,prior_exact_callbacks=True,paired_local_samples=len(common),paired_local_position_rms_m=math.sqrt(sum(x*x for x in dist)/len(dist)),arms=arms,ndt_candidate_health_screen_pass=health,ndt_geometry_screen_pass=observable,geometry_scope='point-to-plane Jacobian spectrum, translation m and rotation scaled by 10m; not covariance or accuracy; threshold provisional',profile_b_qualified=False,independent_accuracy=False,promotion=False)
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
    elif x.action=='hash-packets':
        root=Path('split-private');write(s.OUT/'packet-source.json',dict(local_pose_sha256=digest(root/'local.txt'),packet_manifest_sha256=digest(root/'packets.txt'),cloud_sha256={f.name:digest(f) for f in sorted(root.glob('scan-*.pcd'))}))
    else:evaluate(p)
if __name__=='__main__':main()
