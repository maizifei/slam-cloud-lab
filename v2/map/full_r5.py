"""Full-duration continuation of the successful D1 diagnostic, no estimator promotion."""
import argparse,hashlib,json,math,os,sqlite3,tempfile,zipfile
from pathlib import Path
import a1,full,full_r4 as base,startup_diag as diag
from native import read,write,require,digest,check_input
HERE=Path(__file__).resolve().parent
REQ=HERE/'a1-full-r5-request.json'
OUT=Path('evidence/v2-map-full-r5')
D1=Path('d1-private')
ARMS=('reliable1','reliable2')
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A1-F-R5',base_request='a1-full-r4-request.json',diagnostic_request='a1-startup-diag-request.json',diagnostic_run=50747355076,diagnostic_raw_artifact=17415796937,diagnostic_raw_digest='sha256:4abf8eb683afa78d20183fc83a38098b36d04cf88141e2850b7b0f7a944ce718',diagnostic_patch_sha256='8d9d1bf8d3f47e88f7eeaa52b7ebd632afb21ca2d7ffe4e785633e24af6ce2b9',duration_s=None,rate=1.,arms=list(ARMS),promotion=False,gnss_replayed=False,hf_launched=False),'unsupported full diagnostic request')
    p=base.resolve(read(base.REQUEST));p.update(r);return p
def member(z,name,limit=2*1024**2):
    require(z.namelist().count(name)==1 and z.getinfo(name).file_size<=limit,'D1 archive member lock')
    return z.read(name)
def d1_evidence(z,p,root):
    q=json.loads(member(z,'repeatability.json'));g=json.loads(member(z,'gate.json'));b=json.loads(member(z,'build-receipt.json'))
    prior=json.loads(member(z,'resolved-plan.json'))
    require(prior['experiment_id']=='V2-P1-07-A1-D1' and all(prior[k]==p[k] for k in ('contract_key','algorithm_snapshot','map_sha256','localization_config_sha256','semantic_lock_sha256','historical_sha256')),'D1 input provenance')
    require(q['qualification_pass'] and g['short_reliable_pass'] and not g['promotion'] and not g['full_map_repeatability_pass'],'D1 gate not passed')
    require(all(q['trials'][k]['delivery_pass'] and q['trials'][k]['short_screen_pass'] for k in ARMS),'D1 reliable arms failed')
    require(hashlib.sha256(member(z,'map-startup-diag.patch')).hexdigest()==p['diagnostic_patch_sha256'],'D1 patch mismatch')
    manifest=json.loads(member(z,'expected_receipt_manifest.json'))
    for k in ('imu','lidar'):
        name=f'expected_{k}.stamps';raw=member(z,name);(root/name).write_bytes(raw);v,bad=diag.parse(root/name)
        require(not bad and len(v)==manifest['counts'][k] and diag.seqsha(v)==manifest['sha256'][k],'D1 receipt lock')
    a=member(z,'reliable1/localization_imu.tum');require(a==member(z,'reliable2/localization_imu.tum'),'D1 pair not identical')
    (root/'trajectory.tum').write_bytes(a)
    write(root/'manifest.json',manifest);write(root/'build-receipt.json',b)
    write(root/'startup.json',dict(init_windows=q['trials']['reliable1']['init_windows'],icp_attempts=q['trials']['reliable1']['icp_attempts']))
    return dict(run=p['diagnostic_run'],artifact=p['diagnostic_raw_artifact'],digest=p['diagnostic_raw_digest'],prefix_samples=len(a1.trajectory(root/'trajectory.tum')),trajectory_sha256=digest(root/'trajectory.tum'),prior_build=b)
def recover(p):
    import sys;sys.path.insert(0,str(HERE.parent))
    from map_checkpoint import gh_download
    D1.mkdir(mode=0o700);D1.chmod(0o700)
    with tempfile.TemporaryDirectory() as td:
        z=Path(td)/'d1.zip';gh_download(os.environ['GITHUB_REPOSITORY'],p['diagnostic_raw_artifact'],z,p['diagnostic_raw_digest'])
        with zipfile.ZipFile(z) as f:write(OUT/'d1_provenance.json',d1_evidence(f,p,D1))
    a1.recover_map(p)
def expected(p):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    db=Path('runner-input/sensors/converted_0.db3');vals={'imu':[],'lidar':[]};types={'imu':Imu,'lidar':CustomMsg}
    prior=read(D1/'manifest.json');cut=int(prior['end_ns']);prefix={'imu':[],'lidar':[]}
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        start,end=c.execute('select min(timestamp),max(timestamp) from messages').fetchone()
        require(str(start)==prior['start_ns'] and start<cut<end,'D1 timeline differs')
        for t,topic,blob in c.execute('select messages.timestamp,topics.name,messages.data from messages join topics on messages.topic_id=topics.id where topics.name in (?,?) order by messages.timestamp,messages.id',tuple(diag.TOPICS)):
            k=diag.TOPICS[topic];x=deserialize_message(blob,types[k]).header.stamp;stamp=x.sec*10**9+x.nanosec;vals[k].append(stamp)
            if t<cut:prefix[k].append(stamp)
    for k,v in vals.items():
        old,bad=diag.parse(D1/f'expected_{k}.stamps');require(not bad and prefix[k]==old and len(v)>len(old),'full input prefix differs from D1')
        (OUT/f'expected_{k}.stamps').write_text(''.join(f'{x//10**9} {x%10**9}\n' for x in v))
    write(OUT/'expected_receipt_manifest.json',dict(start_ns=str(start),end_ns=str(end),d1_cut_ns=str(cut),counts={k:len(v) for k,v in vals.items()},sha256={k:diag.seqsha(v) for k,v in vals.items()},d1_prefix_exact=True,scope='complete sensor record-time order; precise callback header stamp'))
def build_check(p):
    b=read(OUT/'build-receipt.json');old=read(D1/'build-receipt.json');require(digest(OUT/'map-startup-diag.patch')==p['diagnostic_patch_sha256'],'diagnostic patch changed')
    require(b['frozen_binary_sha256']==old['frozen_binary_sha256'],'frozen binary changed')
    for k,v in old['diagnostic_sha256'].items():
        if k.endswith('.cpp'):require(b['diagnostic_sha256'][k]==v,'diagnostic source changed')
    key='map-diag-install/super_lio/lib/super_lio/relocation_node'
    write(OUT/'diagnostic_build_comparison.json',dict(same_source=True,binary_equal=b['diagnostic_sha256'][key]==old['diagnostic_sha256'][key],prior_sha256=old['diagnostic_sha256'][key],current_sha256=b['diagnostic_sha256'][key]))
def qualify(r,c,d1_count):
    o=r['observations']
    return bool(full.full_gate(r,c) and r['delivery_pass'] and r['qos_pass'] and r['startup_telemetry_equal'] and r['prefix_vs_d1']['pairs']>=.95*d1_count and r['d1_vs_prefix']['pairs']>=.95*d1_count and all(a['rmse_m'] is not None and a['rmse_m']<=.20 for a in (r['prefix_vs_d1'],r['d1_vs_prefix'])) and o.get('frames',0)>=.95*len(c) and o.get('nonfinite_records')==0 and o.get('zero_constraint_frames')==0)
def evaluate(p):
    m=check_input(Path('runner-input'));r=read(OUT/'data-evidence/bag_audit.json')
    require(base.verify(p,r['current'],m['files'])==r,'replay sensor input changed')
    require(digest(a1.MAP_PATH)==p['map_sha256'] and digest(a1.MAP_INPUT/'localization.yaml')==p['localization_config_sha256'] and digest(a1.MAP_STORE/'historical_c.tum')==p['historical_sha256'],'map/reference/config changed')
    build_check(p)
    manifest=read(OUT/'expected_receipt_manifest.json');vals={}
    for k in ('imu','lidar'):
        v,bad=diag.parse(OUT/f'expected_{k}.stamps');require(not bad and len(v)==manifest['counts'][k] and diag.seqsha(v)==manifest['sha256'][k],'expected receipt changed');vals[k]=v
    c=a1.trajectory(a1.MAP_STORE/'historical_c.tum');require(len(c)==p['historical_samples'],'historical count changed')
    d1=a1.trajectory(D1/'trajectory.tum');startup=read(D1/'startup.json');stop=int(manifest['d1_cut_ns'])/1e9
    trials={};tracks={}
    for arm in ARMS:
        d=OUT/arm;rs={k:diag.receipt(v,*diag.parse(d/f'{k}.stamps')) for k,v in vals.items()}
        graph=read(d/'qualification.json') if (d/'qualification.json').exists() else {}
        qos_ok=bool(graph.get('qualification_pass')) and all(any(e['name']=='super_lio' and e['reliability']=='1' for e in graph.get('sensor_subscriptions',{}).get(t,[])) for t in diag.TOPICS)
        r=dict(arm=arm,delivery=rs,delivery_pass=all(r['exact_ordered_match'] for r in rs.values()),qos_pass=qos_ok,full_repeatability_pass=False)
        log=(d/'localization.log').read_text(errors='replace') if (d/'localization.log').exists() else ''
        r['init_windows']=[l.split('MAP_DIAG_INIT_FRAME ',1)[1] for l in log.splitlines() if 'MAP_DIAG_INIT_FRAME ' in l][:120]
        r['icp_attempts']=[l.split('MAP_DIAG_ICP ',1)[1].split(' init_guess=')[0] for l in log.splitlines() if 'MAP_DIAG_ICP ' in l][:20]
        r['startup_telemetry_equal']=all(r[k]==startup[k] for k in startup)
        r['observations']=diag.obs_metrics(log)
        try:
            r['runtime_exit']=int((d/'exit-code.txt').read_text());path=d/'localization_imu.tum';a=a1.trajectory(path)
            pref=[v for v in a if v[0]<=stop];require(len(pref)>1,'missing D1 prefix')
            r.update(trajectory_sha256=digest(path),stats=full.full_stats(a),vs_historical_c=a1.compare(a,c),historical_c_vs_run=a1.compare(c,a),prefix_vs_d1=a1.compare(pref,d1),d1_vs_prefix=a1.compare(d1,pref))
            r['full_repeatability_pass']=qualify(r,c,len(d1));tracks[arm]=a
        except (OSError,ValueError,KeyError) as e:r['failure']=str(e)
        trials[arm]=r;write(d/'sensor_delivery_audit.json',dict(arm=arm,delivery=rs,delivery_pass=r['delivery_pass'],qos_pass=qos_ok))
    pair=a1.compare(*[tracks[k] for k in ARMS]) if len(tracks)==2 else None
    reverse=a1.compare(*[tracks[k] for k in reversed(ARMS)]) if pair else None
    good=bool(all(t['full_repeatability_pass'] for t in trials.values()) and all(q and q['pairs']>=.95*len(c) and q['rmse_m'] is not None and q['rmse_m']<=.20 for q in (pair,reverse)))
    write(OUT/'repeatability.json',dict(experiment_id=p['experiment_id'],scope='full standalone map repeatability; D1 and historical C not GT',trials=trials,pair=pair,pair_reverse=reverse,historical_samples=len(c),qualification_pass=good,profile_b_qualified=False,promotion=False))
    write(OUT/'gate.json',dict(full_map_repeatability_pass=good,map_hf_precision_pass=False,profile_b_qualified=False,promotion=False))
    require(good,'full reliable diagnostic repeatability failed')
def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['plan','recover','prepare','expected','evaluate']);a=ap.parse_args();p=resolve(read(REQ))
    base.OUT=a1.OUT=OUT
    if a.action=='plan':
        write(OUT/'resolved-plan.json',p)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+p['contract_key']+'\nsnapshot='+p['decoder_snapshot']+'\n')
    elif a.action=='recover':recover(p)
    elif a.action=='prepare':base.prepare(p);build_check(p)
    elif a.action=='expected':expected(p)
    else:evaluate(p)
if __name__=='__main__':main()
