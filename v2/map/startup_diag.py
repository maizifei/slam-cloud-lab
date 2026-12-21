"""Bounded map diagnosis; historical C is repeatability evidence only."""
import argparse,collections,hashlib,math,os,re,sqlite3,struct
from pathlib import Path
import full_r4 as base
import a1
from native import read,write,require,digest,check_input
HERE=Path(__file__).resolve().parent
REQ=HERE/'a1-startup-diag-request.json'
OUT=Path('evidence/v2-map-startup-d1')
ARMS=('best_effort','reliable1','reliable2')
TOPICS={'/livox/imu':'imu','/rtk/livox_lidar':'lidar'}
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A1-D1',prior_run=50738929326,prior_artifact=17413995759,prior_artifact_sha256='90758d0cc8e9b25b232d7e29dd4f547b2b21165439947d1c4971a5ea166f8575',base_request='a1-full-r4-request.json',duration_s=90,arms=list(ARMS),rate=1.0,promotion=False,gnss_replayed=False,hf_launched=False),'diagnosis request changed')
    p=base.resolve(read(base.REQUEST));p.update(r);return p
def seqsha(a):
    h=hashlib.sha256()
    for x in a:h.update(struct.pack('<q',x))
    return h.hexdigest()
def parse(path):
    vals=[];bad=0
    if not path.is_file():return vals,1
    for line in path.read_text().splitlines():
        try:
            s,n=map(int,line.split())
            if not 0<=n<1000000000:raise ValueError
            vals.append(s*1000000000+n)
        except ValueError:bad+=1
    return vals,bad
def receipt(expected,actual,bad):
    e,a=collections.Counter(expected),collections.Counter(actual)
    return dict(expected_count=len(expected),actual_count=len(actual),missing=sum((e-a).values()),extra=sum((a-e).values()),malformed=bad,exact_ordered_match=expected==actual and not bad,expected_sha256=seqsha(expected),actual_sha256=seqsha(actual))
def expected(plan):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    db=Path('runner-input/sensors/converted_0.db3')
    types={'imu':Imu,'lidar':CustomMsg};vals={'imu':[],'lidar':[]}
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        start=c.execute('select min(timestamp) from messages').fetchone()[0]
        end=start+plan['duration_s']*1000000000
        require(c.execute('select count(*) from messages where timestamp=?',(end,)).fetchone()[0]==0,'ambiguous playback boundary')
        for topic,blob in c.execute('select topics.name,messages.data from messages join topics on messages.topic_id=topics.id where messages.timestamp<? and topics.name in (?,?) order by messages.timestamp,messages.id',(end,*TOPICS)):
            k=TOPICS[topic];x=deserialize_message(blob,types[k]).header.stamp
            vals[k].append(x.sec*1000000000+x.nanosec)
    for k,v in vals.items():
        require(len(v)>0,'empty expected input');(OUT/f'expected_{k}.stamps').write_text(''.join(f'{x//10**9} {x%10**9}\n' for x in v))
    write(OUT/'expected_receipt_manifest.json',dict(start_ns=str(start),end_ns=str(end),counts={k:len(v) for k,v in vals.items()},sha256={k:seqsha(v) for k,v in vals.items()},scope='ROS bag record time prefix, callback header stamps (exact integers); no reference info'))
def obs_metrics(log):
    pattern=r'MAP_DIAG_OBS stamp=([\d.]+) iter=(\d+) pts=(\d+) candidates=(\d+) used=(\d+) info_trace=([^ ]+) rhs_norm=([^ ]+) norm=([^\s]+)'
    rows=[]
    for m in re.findall(pattern,log):
        try:rows.append((float(m[0]),int(m[1]),int(m[2]),int(m[3]),int(m[4]),float(m[5]),float(m[6]),float(m[7])))
        except ValueError:continue
    nonfinite=sum(not all(math.isfinite(x) for x in r) for r in rows)
    rows=[r for r in rows if all(math.isfinite(x) for x in r)]
    if not rows:return dict(iteration_records=0,nonfinite_records=nonfinite)
    first={};peak=0.
    # Keep the final logged iteration at each scan timestamp, not count iterations as frames.
    frames={r[0]:r for r in rows}
    for stamp,r in frames.items():
        for key,p in [('used_zero',r[4]==0),('used_lt_20',r[4]<20),('p_norm_gt_100',r[7]>100)]:
            if p and key not in first:first[key]=dict(stamp=stamp,relative_s=stamp-rows[0][0],used=r[4],position_norm_m=r[7])
        peak=max(peak,r[7])
    return dict(iteration_records=len(rows),nonfinite_records=nonfinite,frames=len(frames),first_events=first,zero_constraint_frames=sum(r[4]==0 for r in frames.values()),min_used=min(r[4] for r in frames.values()),peak_position_norm_m=peak)
def evaluate(p):
    m=check_input(Path('runner-input'));r=read(OUT/'data-evidence/bag_audit.json')
    require(base.verify(p,r['current'],m['files'])==r,'replay sensor input changed')
    require(digest(a1.MAP_PATH)==p['map_sha256'] and digest(a1.MAP_INPUT/'localization.yaml')==p['localization_config_sha256'] and digest(a1.MAP_STORE/'historical_c.tum')==p['historical_sha256'],'map/reference/config changed')
    manifest=read(OUT/'expected_receipt_manifest.json');vals={}
    for k in ('imu','lidar'):
        v,bad=parse(OUT/f'expected_{k}.stamps');require(not bad and len(v)==manifest['counts'][k] and seqsha(v)==manifest['sha256'][k],'expected receipt changed');vals[k]=v
    start=int(manifest['start_ns'])/1e9;end=int(manifest['end_ns'])/1e9
    c=[r for r in a1.trajectory(a1.MAP_STORE/'historical_c.tum') if start<=r[0]<=end]
    trials={};trajectories={}
    for arm in ARMS:
        d=OUT/arm;rs={k:receipt(v,*parse(d/f'{k}.stamps')) for k,v in vals.items()}
        graph=read(d/'qualification.json') if (d/'qualification.json').exists() else {}
        reliable=arm.startswith('reliable')
        qos_ok=bool(graph.get('qualification_pass')) and all(any(e['name']=='super_lio' and e['reliability']==('1' if reliable else '2') for e in graph.get('sensor_subscriptions',{}).get(t,[])) for t in TOPICS)
        x=dict(arm=arm,delivery=rs,delivery_pass=all(r['exact_ordered_match'] for r in rs.values()),qos_pass=qos_ok,short_screen_pass=False)
        log=(d/'localization.log').read_text(errors='replace') if (d/'localization.log').exists() else ''
        x['init_windows']=[l.split('MAP_DIAG_INIT_FRAME ',1)[1] for l in log.splitlines() if 'MAP_DIAG_INIT_FRAME ' in l][:120]
        x['icp_attempts']=[l.split('MAP_DIAG_ICP ',1)[1].split(' init_guess=')[0] for l in log.splitlines() if 'MAP_DIAG_ICP ' in l][:20]
        x['observations']=obs_metrics(log)
        try:
            x['runtime_exit']=int((d/'exit-code.txt').read_text());a=[v for v in a1.trajectory(d/'localization_imu.tum') if start<=v[0]<=end]
            require(len(a)>1,'no trajectory')
            x.update(stats=a1.stats(a),vs_historical_c=a1.compare(a,c),historical_c_vs_run=a1.compare(c,a))
            x['short_screen_pass']=bool(a1.short_gate(x,len(c)) and x['historical_c_vs_run']['pairs']>=.95*len(c) and x['historical_c_vs_run']['rmse_m'] is not None and x['historical_c_vs_run']['rmse_m']<=.20)
            trajectories[arm]=a
        except (OSError,ValueError) as exc:x['failure']=str(exc)
        trials[arm]=x
        write(d/'sensor_delivery_audit.json',dict(arm=arm,delivery=rs,delivery_pass=x['delivery_pass'],qos_pass=qos_ok))
    pair=a1.compare(trajectories['reliable1'],trajectories['reliable2']) if all(k in trajectories for k in ARMS[1:]) else None
    pair_reverse=a1.compare(trajectories['reliable2'],trajectories['reliable1']) if pair else None
    good=all(trials[k]['short_screen_pass'] and trials[k]['delivery_pass'] and trials[k]['qos_pass'] and trials[k]['observations']['iteration_records']>0 and trials[k]['observations']['nonfinite_records']==0 for k in ARMS[1:]) and all(q and q['pairs']>=.95*len(c) and q['rmse_m'] is not None and q['rmse_m']<=.20 for q in (pair,pair_reverse))
    write(OUT/'repeatability.json',dict(experiment_id=p['experiment_id'],scope='90s map startup/constraint diagnosis; historic C not GT',trials=trials,historical_samples=len(c),reliable_pair=pair,reliable_pair_reverse=pair_reverse,qualification_pass=good,full_map_repeatability_pass=False,profile_b_qualified=False,promotion=False))
    write(OUT/'gate.json',dict(short_reliable_pass=good,full_map_repeatability_pass=False,map_hf_precision_pass=False,profile_b_qualified=False,promotion=False))
    require(good,'map diagnostic short reliable gate not passed; inspect startup/constraint telemetry')
def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['plan','recover','prepare','expected','evaluate']);a=ap.parse_args();p=resolve(read(REQ))
    base.OUT=a1.OUT=OUT
    if a.action=='plan':
        write(OUT/'resolved-plan.json',p)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+p['contract_key']+'\nsnapshot='+p['decoder_snapshot']+'\n')
    elif a.action=='recover':a1.recover_map(p)
    elif a.action=='prepare':base.prepare(p)
    elif a.action=='expected':expected(p)
    else:evaluate(p)
if __name__=='__main__':main()
