"""V2-07-A1: separate sensor-only map startup repeatability, no HF or GNSS.
Historic clean C trajectory is offline comparison only; not independent GT.
"""
import argparse,bisect,hashlib,json,math,os,shutil,sys,zipfile,tempfile,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'runner'))
from native import case,read,write,require,digest,verify,publish,restore,check_input,HISTORY
REQUEST=HERE/'a1-request.json'
RETRY_REQUEST=HERE/'a1-retry-request.json'
DATA=('rtk-slam','construction_seq2')
OUT=Path('evidence/v2-map-a1')
MAP_PATH=Path('ws/src/super-lio/src/super_lio/run14c-map/map.pcd')
MAP_STORE=Path('map-reference')
MAP_INPUT=Path('map-input')
def resolve(r):
    expected=dict(experiment_id='V2-P1-07-A1',dataset=DATA[0],query_sequence=DATA[1],map_sequence='construction_seq1',
        map_sha256='cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5',
        localization_config_sha256='036f842a2eeea9c1481c924b6af996434243cbd3b1b202f7e39343666877ba95',
        algorithm_snapshot='78fd3702bfae619f37629aa3558969e0f99ea401',rate=1,duration_s=90,repeats=2,profile='standalone_map_startup_diagnostic',promotion=False,
        recovery_artifact_id=17350761449,recovery_artifact_digest='sha256:f9fcec077bc183be8758b74357047c4abb57b268da6e02ffb7f9c8d739e025cb')
    require(r.get('experiment_id') in ('V2-P1-07-A1','V2-P1-07-A1-R'),'unsupported experiment ID')
    expected['experiment_id']=r['experiment_id']
    require(r==expected,'unsupported map probe request')
    s=case(*DATA)
    return dict(r,decoder_snapshot=s['snapshot'],contract_key=s['contract_key'],gnss_replayed=False,hf_launched=False,full_qualification=False)
def member(z,path,limit=20*1024**2):
    require(z.namelist().count(path)==1,'missing or duplicate frozen member '+path)
    require(z.getinfo(path).file_size<=limit,'oversize member '+path)
    return z.read(path)
def recover_map(plan):
    # Known verified 90-day checkpoint, with original B/C ZIP fallback only.
    sys.path.insert(0,str(HERE.parent))
    from map_checkpoint import gh_download,unpack_checkpoint,verify_inner
    spec=read(HERE.parent/'map-checkpoint.json')
    out=Path('map-recovery');out.mkdir(mode=0o700)
    repo=os.environ['GITHUB_REPOSITORY']
    try:
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'checkpoint.zip'
            gh_download(repo,plan['recovery_artifact_id'],p,plan['recovery_artifact_digest'])
            unpack_checkpoint(p,spec,out)
        source=dict(kind='pinned_checkpoint',artifact_id=plan['recovery_artifact_id'],digest=plan['recovery_artifact_digest'])
    except (OSError,ValueError,KeyError,zipfile.BadZipFile,subprocess.CalledProcessError):
        for a in spec['artifacts']:
            if a['id'] not in (17066024061,17070950824):continue
            p=out/f"artifact-{a['id']}.zip"
            gh_download(repo,a['id'],p,a['digest']);verify_inner(p.read_bytes(),a)
        source=dict(kind='original_b_c_artifacts')
    write(OUT/'provenance.json',dict(experiment_id=plan['experiment_id'],recovered_from=source,originals=[a for a in spec['artifacts'] if a['id'] in (17066024061,17070950824)]))
def read_map_products(plan,recovery):
    # Original inner ZIPs were digest/CRC verified by map_checkpoint before this step.
    locks=read(HERE.parent/'map-checkpoint.json')['artifacts'];ids={a['id']:a for a in locks}
    for aid in [17066024061,17070950824]:
        p=recovery/f'artifact-{aid}.zip'
        require('sha256:'+digest(p)==ids[aid]['digest'],'map product archive digest mismatch')
    with zipfile.ZipFile(recovery/'artifact-17066024061.zip') as z:
        cloud=member(z,'map.pcd');b=json.loads(member(z,'map_manifest.json'))
    with zipfile.ZipFile(recovery/'artifact-17070950824.zip') as z:
        config=member(z,'run14c/localization.yaml');c=json.loads(member(z,'run14c/source_map_manifest.json'))
        initial=json.loads(member(z,'run14c/initial_hypothesis.json'))
        baseline=member(z,'run14c/localization_imu.tum')
    require(b==c and b['map_sha256']==plan['map_sha256'] and b['source_sequence']==plan['map_sequence'] and b['query_sequence_reserved']==plan['query_sequence'] and b['uses_query_data'] is False and b['uses_gnss_in_mapping'] is False,'map provenance mismatch')
    require(hashlib.sha256(cloud).hexdigest()==plan['map_sha256'],'PCD mismatch')
    require(hashlib.sha256(config).hexdigest()==plan['localization_config_sha256'],'C configuration mismatch')
    require(initial['query_truth_used'] is False,'query GT initialization prohibited')
    # In legacy Run14-C initial hypothesis was the same-start map pose; query RTK startup difference was diagnostic only.
    import yaml
    p=yaml.safe_load(config)['/**']['ros__parameters']
    require(not p['lio.map.save_map'] and not p['lio.relocation.update_map'] and p['lio.map.map_name']=='map.pcd' and p['lio.map.save_map_dir']=='run14c-map','not read-only map')
    require(p['lio.ros.imu_topic']=='/livox/imu' and p['lio.ros.lidar_topic']=='/rtk/livox_lidar','sensor contract mismatch')
    require(p['lio.relocation.init_pose']==initial['initial_pose_xyz_rpy_deg'],'initial hypothesis mismatch')
    return cloud,config,baseline,b
def prepare(plan):
    s=case(*DATA);require(s['contract_key']==plan['contract_key']==os.environ.get('CASE_KEY',plan['contract_key']),'data key changed')
    m=verify(s,Path('dataset-work/bundle'));require(m['files']['sensors/metadata.yaml']==HISTORY[DATA]['metadata'],'metadata not historical B1')
    publish(s,Path('dataset-work/bundle'),Path('runner-store'));public=restore(s,Path('runner-store'),Path('runner-input'));check_input(Path('runner-input'))
    cloud,cfg,baseline,b=read_map_products(plan,Path('map-recovery'))
    MAP_STORE.mkdir(mode=0o700);MAP_STORE.chmod(0o700);(MAP_STORE/'historical_c.tum').write_bytes(baseline)
    MAP_INPUT.mkdir();(MAP_INPUT/'localization.yaml').write_bytes(cfg);(MAP_INPUT/'localization.yaml').chmod(0o444);MAP_INPUT.chmod(0o555)
    MAP_PATH.parent.mkdir(exist_ok=True);MAP_PATH.write_bytes(cloud);MAP_PATH.chmod(0o444);MAP_PATH.parent.chmod(0o555)
    write(OUT/'map_manifest.json',b);write(OUT/'input-manifest.json',public)
    write(OUT/'cache-receipt.json',dict(experiment_id=plan['experiment_id'],contract_key=s['contract_key'],cold_publish=True,warm_restore=True,verified_payload=True,reference_excluded=True,scope='runner-local'))
    write(OUT/'runner-source.json',dict(map_sha256=digest(MAP_PATH),config_sha256=digest(MAP_INPUT/'localization.yaml'),historical_c_sha256=digest(MAP_STORE/'historical_c.tum'),historical_c_scope='repeatability only; not query truth',reference_excluded=True))
    shutil.copytree('dataset-work/data-evidence',OUT/'data-evidence')
    shutil.rmtree('dataset-work');shutil.rmtree('map-recovery')
def trajectory(path):
    rows=[]
    for line in path.read_text().splitlines():
        v=list(map(float,line.split()));require(len(v)==8 and all(math.isfinite(x) for x in v) and abs(math.sqrt(sum(t*t for t in v[4:]))-1)<.002,'invalid TUM')
        require(not rows or v[0]>rows[-1][0],'non-monotonic stamps');rows.append(v)
    require(len(rows)>1,'missing trajectory')
    return rows
def compare(a,b,tolerance=.07):
    ts=[r[0] for r in b];pairs=[];first={}
    for r in a:
        i=bisect.bisect_left(ts,r[0]);i=min(range(max(0,i-1),min(len(ts),i+1)),key=lambda j:abs(ts[j]-r[0]))
        if abs(ts[i]-r[0])>tolerance:continue
        e=math.dist(r[1:4],b[i][1:4]);pairs.append((r[0],e))
        for threshold in (.2,.5,1,5,10,100):
            k=str(threshold)
            if e>threshold and k not in first:first[k]={'timestamp':r[0],'relative_to_first_pose_s':r[0]-a[0][0],'error_m':e}
    return dict(pairs=len(pairs),rmse_m=math.sqrt(sum(e*e for _,e in pairs)/len(pairs)) if pairs else None,first_crossings=first)
def stats(a):
    return dict(samples=len(a),start=a[0][0],end=a[-1][0],span_s=a[-1][0]-a[0][0],max_norm_m=max(math.dist(r[1:4],[0,0,0]) for r in a),max_step_m=max(math.dist(x[1:4],y[1:4]) for x,y in zip(a,a[1:])))
def short_gate(result,expected):
    s=result['stats'];c=result['vs_historical_c']
    return bool(result['runtime_exit']==0 and expected>=700 and s['samples']>=.95*expected and c['pairs']>=.95*expected and c['rmse_m'] is not None and c['rmse_m']<=.20 and s['max_norm_m']<1000 and s['max_step_m']<=2.)
def evaluate(plan):
    m=check_input(Path('runner-input'));require(digest(MAP_PATH)==plan['map_sha256'] and digest(MAP_INPUT/'localization.yaml')==plan['localization_config_sha256'],'map or config changed')
    start=min(t['first_record_ns'] for t in m['topic_inventory'].values())/1e9;end=start+plan['duration_s']
    c=[r for r in trajectory(MAP_STORE/'historical_c.tum') if start<=r[0]<=end]
    result=dict(experiment_id=plan['experiment_id'],scope='90 s startup diagnostic, historical C not GT',requested_start_s=start,requested_end_s=end,historical_samples=len(c),runs=[],pair=None,qualification_pass=False,full_qualification=False,promotion=False,gnss_replayed=False,hf_launched=False)
    arms=[]
    for i in (1,2):
        out=OUT/f'r{i}'
        r=dict(id=f'r{i}',runtime_exit=int((out/'exit-code.txt').read_text()),short_screen_pass=False)
        try:
            a=[row for row in trajectory(out/'localization_imu.tum') if start<=row[0]<=end]
            require(len(a)>1,'no trajectory in window')
            r.update(stats=stats(a),vs_historical_c=compare(a,c))
            r['short_screen_pass']=short_gate(r,len(c))
            arms.append(a)
        except (ValueError,OSError) as e:r['failure']=str(e)
        result['runs'].append(r)
    if len(arms)==2:
        result['pair']=compare(*arms)
    pair=result['pair'];result['qualification_pass']=bool(all(r['short_screen_pass'] for r in result['runs']) and pair is not None and pair['pairs']>=.95*len(c) and pair['rmse_m'] is not None and pair['rmse_m']<=.20)
    write(OUT/'repeatability.json',result)
    write(OUT/'gate.json',dict(short_startup_screen_pass=result['qualification_pass'],full_map_repeatability_pass=False,map_hf_precision_pass=False,profile_b_qualified=False,promotion=False))
    print(json.dumps(result,indent=2))
    require(result['qualification_pass'],'short startup repeatability screen failed; see diagnostics')
def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['plan','recover','prepare','evaluate']);a=p.parse_args();plan=resolve(read(RETRY_REQUEST if os.environ.get('V2_MAP_RETRY')=='1' else REQUEST))
    if a.action=='plan':
        write(OUT/'resolved-plan.json',plan)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+plan['contract_key']+'\nsnapshot='+plan['decoder_snapshot']+'\n')
    elif a.action=='recover':recover_map(plan)
    elif a.action=='prepare':prepare(plan)
    else:evaluate(plan)
if __name__=='__main__':main()
