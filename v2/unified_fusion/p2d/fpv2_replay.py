#!/usr/bin/env python3
"""Same archived recorded sensor bag, two isolated 1x runs using one candidate.
No historical outputs or reference trajectory enter the estimator.
"""
import collections,hashlib,json,math,os,signal,sqlite3,struct,subprocess,sys,time,statistics
from pathlib import Path
import yaml
LOCK=json.loads(Path(__file__).with_name('fpv2-lock.json').read_text())
TOPICS=LOCK['counts']; IMU='/os_cloud_node/imu/data_raw'; LIO='/lio/odom'; GNSS='/rtk/fixed'
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def write(p,q):p.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
def tape(bag):
    db=bag/'f2a2-bag_0.db3';ts=collections.defaultdict(list);records=collections.defaultdict(list);h=hashlib.sha256()
    assert sha(db)==LOCK['files']['f2a2-bag/f2a2-bag_0.db3']
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        topics={i:(n,t,f) for i,n,t,f in c.execute('SELECT id,name,type,serialization_format FROM topics')}
        assert {n for n,_,_ in topics.values()}==TOPICS.keys() and all(f=='cdr' for _,_,f in topics.values())
        for i,t,d in c.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id'):
            n,typ,f=topics[i];assert d[:2] in (b'\x00\x01',b'\x00\x00')
            sec,ns=struct.unpack_from(('<' if d[1]==1 else '>')+'iI',d,4);assert 0<=ns<10**9
            ts[n].append(sec*10**9+ns);records[n].append(t)
            a=json.dumps([n,typ,f,t],separators=(',',':')).encode();h.update(struct.pack('>Q',len(a))+a+struct.pack('>Q',len(d))+d)
    assert {k:len(v) for k,v in ts.items()}==TOPICS
    summary={}
    for k,v in ts.items():
        dt=[(b-a)*1e-9 for a,b in zip(v,v[1:])];assert min(dt)>0
        summary[k]=dict(count=len(v),median_interval_s=statistics.median(dt),min_interval_s=min(dt),max_interval_s=max(dt),max_abs_record_header_s=max(abs(a-b) for a,b in zip(v,records[k]))*1e-9,header_sha256=hashlib.sha256(''.join(f'{x}\n' for x in v).encode()).hexdigest())
    return dict(physical_db_sha256=sha(db),canonical_cdr_sha256=h.hexdigest(),topics=summary,reference_excluded=True,quality_clock_causal_verified=False),ts

def prepare(src,dest,arm):
    import shutil
    for f,d in LOCK['files'].items():assert sha(src/f)==d,f
    assert json.loads((src/'f2a2/qualification.json').read_text())['arms']['C2']['association_gate']
    dest.mkdir(parents=True,exist_ok=True);shutil.copytree(src/'f2a2-bag',dest/'bag')
    a=yaml.safe_load((src/'f2a2/C2/params.yaml').read_text());v=a['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert v['gnss_rate_hz']==2. and v['factor_delay_s']==.08 and v['antenna']==[-1.5658688987237988,-0.2759858499340761,-0.2892896335764902]
    v.update(output_dir='/tmp/p2d-output/C00',gnss_gate_profile='recorded_2hz',gnss_quality_mode=arm,alignment_policy='baseline',c1_diagnostics=True)
    (dest/'adapter.yaml').write_text(yaml.safe_dump(a));shutil.copyfile(src/'f2a2/core.yaml',dest/'core.yaml')
    qos={k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in TOPICS}
    (dest/'qos.yaml').write_text(yaml.safe_dump(qos));q,_=tape(dest/'bag');assert q==LOCK['input_receipt'];write(dest/'input.json',q)
    assert set(x.name for x in dest.iterdir())=={'bag','core.yaml','adapter.yaml','qos.yaml','input.json'}

def stop(p):
    if p is None:return None
    if p.poll() is None:
        os.killpg(p.pid,signal.SIGINT)
        try:p.wait(35)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
    return p.returncode

def replay(src,out):
    import rclpy
    from rclpy.node import Node
    out.mkdir(exist_ok=True);d=out/'C00';d.mkdir(exist_ok=True);q,expected=tape(src/'bag');assert q==json.loads((src/'input.json').read_text())
    env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    assert exe.is_file();rclpy.init();node=Node('p2d_replay_readiness');hf=player=None;receipt={}
    with (d/'hf.log').open('w') as hf_log,(d/'player.log').open('w') as player_log:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(src/'core.yaml'),'--params-file',str(src/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hf_log,stderr=subprocess.STDOUT,start_new_session=True)
            deadline=time.monotonic()+40
            while time.monotonic()<deadline:
                assert hf.poll() is None,'estimator exited at startup'
                rclpy.spin_once(node,timeout_sec=.1)
                if all(node.count_subscribers(k)>0 for k in TOPICS):break
            assert all(node.count_subscribers(k)>0 for k in TOPICS),'subscriber readiness failed'
            player=subprocess.Popen(['ros2','bag','play',str(src/'bag'),'--rate','1','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(src/'qos.yaml'),'--topics',*TOPICS],stdout=player_log,stderr=subprocess.STDOUT,start_new_session=True)
            started=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None,'estimator exited during replay';assert time.monotonic()-started<650,'replay timeout';time.sleep(.15)
            receipt.update(player_exit=player.returncode,wall_s=time.monotonic()-started,estimator_alive=hf.poll() is None)
            assert player.returncode==0 and receipt['estimator_alive']
            time.sleep(6)
        finally:
            stop(player);receipt['estimator_exit']=stop(hf);node.destroy_node();rclpy.shutdown();write(out/'execution.json',receipt)
    assert receipt['estimator_exit']==0,receipt
    assert tape(src/'bag')[0]==q;write(out/'input-after.json',q)


def audit(src,out,arm):
    # Refuse to count factor requests alone: match both raw association and actual buffered state.
    q,expected=tape(src/'bag');d=out/'C00';summary=json.loads((d/'adapter_summary.json').read_text());execq=json.loads((out/'execution.json').read_text());policy=json.loads((d/'extended_policy_receipt.json').read_text())
    rec={}
    for topic,f in [(IMU,'imu_received_ns.txt'),(GNSS,'gnss_received_ns.txt')]:
        actual=[int(x) for x in (d/f).read_text().splitlines()];rec[topic]=dict(expected=len(expected[topic]),actual=len(actual),exact=actual==expected[topic])
    lio=[float(x.split()[0]) for x in (d/'lio_local.tum').read_text().splitlines()];rec[LIO]=dict(expected=len(expected[LIO]),actual=len(lio),exact=len(lio)==len(expected[LIO]) and all(abs(a-b*1e-9)<=1e-6 for a,b in zip(lio,expected[LIO])))
    raw=collections.Counter();buffer=collections.Counter();errors=[];maxdt={}
    def item(n,t,k,dt):return (n,round(float(t)*1e6),round(float(k)*1e6),round(float(dt)*1e6))
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            if n not in ('LioAbsolute','GNSS_fixed') or not all(math.isfinite(float(x)) for x in (t,k,dt)) or abs(float(dt))>.025000001 or float(g)!=.025 or int(ok)!=1:errors.append(line.strip());continue
            raw[item(n,t,k,dt)]+=1
        elif 'HF_DIAG_FACTOR,' in line:
            n,t,s,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            if n not in ('LioAbsolute','GNSS_fixed') or s!='buffered' or not all(math.isfinite(float(x)) for x in (t,k,dt)) or abs(float(dt))>.025000001:errors.append(line.strip());continue
            buffer[item(n,t,k,dt)]+=1;maxdt[n]=max(abs(float(dt)),maxdt.get(n,0))
    counts=collections.Counter();
    for key,n in buffer.items():counts[key[0]]+=n
    pol=json.loads((d/'unified_policy_receipt.json').read_text());quality=list(__import__('csv').DictReader((d/'gnss_quality.csv').open()));reasons=collections.Counter(x['reason'] for x in quality)
    gates=dict(exact_sensor_callbacks=all(r['exact'] for r in rec.values()),input_immutable=q==json.loads((out/'input-after.json').read_text()),execution=execq['player_exit']==execq['estimator_exit']==0 and execq['estimator_alive'],policy=policy['profile']=='recorded_2hz' and policy['quality_mode']==arm and not policy['formal_admission'] and pol['factor_delay_s']==.08 and pol['rate_hz']==2.,local_lio_coverage=summary['lio_submitted']>=.98*LOCK['historical_lio_submitted'],positive_lock_and_factors=summary['heading_locked'] and summary['global_samples']>0 and summary['gnss_submitted']>0,strict_actual_factor_association=not errors and raw==buffer and counts=={'LioAbsolute':summary['lio_submitted'],'GNSS_fixed':summary['gnss_submitted']},accounted_gnss_callbacks=summary['gnss_seen']==TOPICS[GNSS]==sum(summary[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and summary['gnss_queue_drop']==summary['gnss_nonmonotonic']==0,quality_variant=(not quality if arm=='off' else bool(quality) and any(x['accepted']=='1' for x in quality)))
    if arm=='off':gates['historical_gnss_count_compatibility']=summary['gnss_submitted']>=.98*LOCK['historical_gnss_submitted'] and summary['gnss_submitted']<=LOCK['historical_gnss_submitted']+4
    report=dict(stage='P2-D1',dataset='fpv2',sequence='ugv_transition00',arm=arm,recorded_lio=True,formal_admission=False,lever_verified=False,reference_evaluation=False,input=q,callbacks=rec,summary=summary,policy=pol,quality_reasons=dict(reasons),factor_counts=dict(counts),factor_max_abs_s=maxdt,actual_raw_equal=raw==buffer,association_errors=len(errors),first_errors=errors[:10],checks=gates,passed=all(gates.values()))
    write(out/'report.json',report);print(json.dumps(report,indent=2));assert report['passed'],gates
if __name__=='__main__':
    action=sys.argv[1];a,b=map(Path,sys.argv[2:4]);
    if action=='prepare':prepare(a,b,sys.argv[4])
    elif action=='replay':replay(a,b)
    elif action=='audit':audit(a,b,sys.argv[4])
    else:raise ValueError(action)
