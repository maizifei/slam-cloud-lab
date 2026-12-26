#!/usr/bin/env python3
"""Map-0 historical asset admission. No HF, no query fitting, no promotion."""
import bisect, collections, csv, decimal, hashlib, json, math, os, pathlib, shutil, struct, subprocess, sys, urllib.request, zipfile

HERE=pathlib.Path(__file__).parent
LOCK=json.loads((HERE/'assets-lock.json').read_text())

def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):return json.loads(p.read_text())
def write(p,x):
    p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def ck(p,h):assert p.is_file() and sha(p)==h, str(p)
def fetch(alias,root):
    x=LOCK['artifacts'][alias]
    z=root/(alias+'.zip')
    if not z.exists():
        base='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(x['id'])
        hdr={'Authorization':'Bearer '+os.environ['GH_TOKEN'],'Accept':'application/vnd.github+json'}
        with urllib.request.urlopen(urllib.request.Request(base,headers=hdr),timeout=60) as f:m=json.load(f)
        assert m['id']==x['id'] and m['digest']==x['digest'] and not m['expired']
        if 'run' in x:assert m['workflow_run']['id']==x['run'] and m['name']==x['name']
        # curl removes the authorization header on the signed cross-origin redirect.
        subprocess.run(['curl','-fsSL','--retry','3','--max-time','300','-H',hdr['Authorization'],base+'/zip','-o',str(z)],check=True,stdout=subprocess.DEVNULL)
    assert z.stat().st_size==x['bytes']
    ck(z,x['digest'].split(':')[1])
    d=root/alias
    d.mkdir(exist_ok=True)
    with zipfile.ZipFile(z) as f:
        assert sum(i.file_size for i in f.infolist())<512*1024**2
        for i in f.infolist():
            p=pathlib.PurePosixPath(i.filename)
            assert not p.is_absolute() and '..' not in p.parts and '\\' not in i.filename and (i.external_attr>>16)&0o170000!=0o120000
        f.extractall(d)
    return d

def controls(seq,root):
    f=root/(seq+'.csv')
    if not f.exists():
        l=LOCK['official']
        subprocess.run(['curl','-fsSL','--retry','3','--max-time','90',
            f'https://raw.githubusercontent.com/{l["repository"]}/{l["revision"]}/ground_truth/{seq}.csv','-o',str(f)],check=True)
    ck(f,LOCK['official']['sha256'][seq])
    r=list(csv.DictReader(f.open()))
    assert r and len(set(x['point_id'] for x in r))==len(r)
    return r

def pcd(p):
    with p.open('rb') as f:
        h={}
        while True:
            raw=f.readline();assert raw and len(raw)<1024
            line=raw.decode('ascii').split()
            if line and not line[0].startswith('#'):h[line[0]]=line[1:]
            if line[:1]==['DATA']:break
        assert h['DATA']==['binary'] and h['FIELDS']==['x','y','z','intensity'] and h['SIZE']==['4']*4
        b=f.read();assert len(b)==int(h['POINTS'][0])*16
    return b

def manifest_files(root,manifest):
    for k,h in manifest['files'].items():ck(root/k,h)

def audit(root,official,out,repo):
    a={k:fetch(k,root) for k in LOCK['artifacts']}
    s=read(a['source']/'source-manifest.json')
    ck(a['source']/'source-manifest.json','379bea3290d1c382e8ed19bfc7fcd4a4dbdb2fdcd9a8a79b5fbb6b3c00ae34b5')
    assert s['source_qualification_pass'] and not s['query_reference_read'] and not s['gnss_replayed'] and not s['hf_run']
    assert s['delivery']['imu']['exact_ordered_match'] and s['delivery']['lidar']['exact_ordered_match']
    ck(a['source']/'local.txt',LOCK['local_sha256'])
    ck(a['source']/'imu.csv',s['imu_csv_sha256'])
    ck(a['source']/'dense/packets.txt',s['packet_manifest_sha256'])
    locals_={row.split()[0]:row.split()[1:] for row in (a['source']/'local.txt').read_text().splitlines()}
    assert len(locals_)==5867==s['local_count'] and s['imu_count']==119819
    packets={}
    for row in (a['source']/'dense/packets.txt').read_text().splitlines():
        f,t,*pose=row.split()
        assert f not in packets and locals_[t]==pose
        ck(a['source']/'dense'/f,s['cloud_sha256'][f])
        packets[f]=dict(source_ns=t,sha256=s['cloud_sha256'][f])
    assert len(packets)==587 and set(packets)==set(s['cloud_sha256'])=={p.name for p in (a['source']/'dense').glob('*.pcd')}
    times=[int(x['source_ns']) for x in packets.values()]
    assert all(a<b for a,b in zip(times,times[1:]))
    for name,manifest in [('base','manifest.json'),('fixed','fixture-manifest.json'),('local_input','manifest.json')]:
        m=read(a[name]/manifest)
        assert not m['query_truth_read']
        manifest_files(a[name],m)
        ck(a[name]/'sensor/local.txt',LOCK['local_sha256'])
        ck(a[name]/'sensor/imu.txt',LOCK['imu_tape_sha256'])
    mapid='rtk_slam_construction_seq1_lio_v1'
    full=read(a['full']/'manifest.json')
    light=read(a['light']/'manifest.json')
    for m in (full,light):
        assert m['map_id']==mapid and m['map_sha256']==LOCK['map_sha256'] and m['source_sequence']=='construction_seq1' and not m['query_data_used_for_retention']
    locked_mapping=read(a['source_preflight']/'c2-source-on/map_manifest.json')
    assert locked_mapping['map_sha256']==LOCK['map_sha256'] and locked_mapping['trajectory_sha256']==LOCK['mapping_trajectory_sha256']
    assert locked_mapping['source_sequence']=='construction_seq1' and locked_mapping['query_sequence_reserved']=='construction_seq2' and not locked_mapping['uses_query_data'] and not locked_mapping['uses_gnss_in_mapping']
    ck(a['full']/'map.pcd',LOCK['map_sha256'])
    groups=collections.defaultdict(collections.Counter)
    b=pcd(a['full']/'map.pcd')
    for i,(x,y,z,intensity) in enumerate(struct.iter_unpack('<ffff',b)):
        assert all(map(math.isfinite,(x,y,z,intensity)))
        groups[(math.floor(x/10),math.floor(y/10))][b[i*16:(i+1)*16]]+=1
    assert len(groups)==164 and len(b)//16==full['point_count']==416818
    total=0
    for x in light['files'].values():
        p=a['light']/x['file'];ck(p,x['sha256'])
        b1=pcd(p);c=collections.Counter(b1[i:i+16] for i in range(0,len(b1),16))
        assert c==groups[tuple(x['xy'])] and len(b1)//16==x['count'] and p.stat().st_size==x['bytes']
        total+=x['count']
    assert len(light['files'])==48 and total==light['point_count']==272031
    q=read(a['query']/'jobs.json')
    assert not q['query_truth_read'] and not q['precomputed_seeds_included']
    assert len(q['jobs'])==566
    seen=set()
    for j in q['jobs']:
        assert set(j)=={'source_ns','release_ns','scan','scan_sha256'} and j['scan'] not in seen
        seen.add(j['scan']);p=packets[j['scan']]
        assert j['source_ns']==p['source_ns'] and j['scan_sha256']==p['sha256'] and int(j['release_ns'])>int(j['source_ns'])
        ck(a['query']/'scans'/j['scan'],p['sha256'])
    startup=set(packets)-seen
    assert startup=={f'scan-{i:04}.pcd' for i in range(21)}
    geo=read(a['fixed']/'georef.json')
    assert geo['qualified'] and geo['source_sequence']=='construction_seq1' and geo['map_sha256']==LOCK['map_sha256']
    assert not geo['query_fit'] and not geo['checkpoint_fit'] and not geo['query_truth_read']
    assert geo['source_trajectory_sha256']==LOCK['mapping_trajectory_sha256']
    for f in (a['full']/'georef.json',a['light']/'georef.json',a['query']/'georef.json'):
        ck(f,sha(a['full']/'georef.json'))
    tape=read(a['fixed']/'map-replay.json')
    assert len(tape['maps'])==547 and tape['approval']['approved']
    bytime={p['source_ns']:p['sha256'] for p in packets.values()}
    for j in tape['maps']:
        r=j['record']
        assert r['map_sha256']==LOCK['map_sha256'] and r['map_id']==mapid and r['parent_frame']=='prior_map' and r['child_frame']=='imu'
        assert r['stamp_ns']==j['source_ns'] and int(j['source_ns'])<=int(j['delivery_ns'])
        assert r['source_cloud_sha256']==bytime[j['source_ns']]
        assert r['covariance_status']=='unqualified' and not r['fusion_eligible'] # historical smoke receipt only
    # Both physical ENU registration and UTM survey calibration must remain separate.
    survey=read(repo/'v2/map/c0b3c-reference-result.json')
    assert survey['map_sha256']==geo['map_sha256'] and not survey['query_pose_fit']
    r1=controls('construction_seq1',official);r2=controls('construction_seq2',official)
    assert len(r1)==len(r2)==16 and sum(r['env']=='indoor' for r in r2)==11
    result=read(a['result']/'qualification.json')
    assert result['paired_controls']==16 and result['comparison_qualified'] and not result['query_truth_fit']
    ctrl={r['point_id']:r for r in result['controls']}
    assert [r['point_id'] for r in r2]==[r['point_id'] for r in result['controls']]
    for r in r2:
        assert int(decimal.Decimal(r['timestamp'])*10**9)==int(ctrl[r['point_id']]['stamp_ns'])
    regression={k:ctrl[k]['errors']['48.22'] for k in LOCK['regression_controls']}
    assert all(math.hypot(*v['full'][:2])>math.hypot(*v['gnss'][:2]) and math.hypot(*v['light'][:2])>math.hypot(*v['gnss'][:2]) for v in regression.values())
    from historical_metrics import metrics
    numbers=metrics(a,r2,result)
    write(out/'construction-receipt.json',dict(stage='Map-0-A',historical_asset_pass=True,
        map_source='construction_seq1',query='construction_seq2',full_tiles=len(groups),light_tiles=len(light['files']),
        full_points=full['point_count'],light_points=total,query_scans=len(packets),startup_scans=len(startup),tracking_scans=len(seen),
        map_observations=len(tape['maps']),lio=len(locals_),imu=s['imu_count'],source_receipt_sha256=sha(a['source']/'source-manifest.json'),
        physical_georef=geo,georef_survey_evaluator_only=survey['map_gravity_aligned_T_utm_map'],
        heldout_survey=survey['map_validation'],control_count=16,regression_controls=regression,metrics=numbers,
        current_unified_live_frontend_verified=False,query_truth_used_online=False,map_covariance_verified=False,promotion=False))
    # Durable seed-free source index. The old packet pose is never copied into a future matcher seed.
    write(out/'scan-index.json',dict(source_artifact=LOCK['artifacts']['source'],source_frame='imu',
        packets=[dict(file=f,**p) for f,p in packets.items()],precomputed_seeds_included=False,release_latency_requires_future_validation=True))

def extension(official,out):
    a=controls('stadtgarten_seq1',official);b=controls('stadtgarten_seq2',official)
    def dist(x,y):return math.hypot(float(x['easting'])-float(y['easting']),float(x['northing'])-float(y['northing']))
    nearest=[min(dist(x,y) for x in a) for y in b]
    aa={r['point_id']:r for r in a}
    reused=[dict(id=r['point_id'],distance_m=dist(r,aa[r['point_id']])) for r in b if r['point_id'] in aa and dist(r,aa[r['point_id']])>1.]
    write(out/'stadtgarten-receipt.json',dict(stage='Map-0-B',source_controls=len(a),query_controls=len(b),
        within_1m=sum(x<=1. for x in nearest),max_nearest_m=max(nearest),same_id_different_location=reused,
        scope='official surveyed control locations only; no trajectory or cloud overlap proof',
        candidate_pair=True,map_precision_admitted=False,query_truth_used_online=False,promotion=False))

if __name__=='__main__':
    action=sys.argv[1];root,official,out=map(pathlib.Path,sys.argv[2:5])
    root.mkdir(parents=True,exist_ok=True);official.mkdir(parents=True,exist_ok=True);out.mkdir(parents=True,exist_ok=True)
    if action=='construction':audit(root,official,out,pathlib.Path(__file__).resolve().parents[3])
    elif action=='extension':extension(official,out)
    else:raise ValueError(action)
