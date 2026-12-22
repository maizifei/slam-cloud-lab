"""Causal 1x pointcloud replay into continuously resident C1 matcher.
The unprivileged worker gets only released PCD hardlinks and source-state lines.
Actual receipt wall time is measured in the dispatcher; no simulated 50ms delivery.
Not a ROS/HF run. The age gate below is an evaluator replay of the current contract.
"""
import argparse,collections,csv,grp,json,math,os,queue,subprocess,threading,time,shutil
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from map_observation_contract import record
from native import digest,read,write,require
from map_bridge_gate import Gate
HERE=Path(__file__).resolve().parent
def distribution(values):
    a=np.asarray(values,dtype=float)
    return dict(count=len(a),min=float(np.min(a)),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(np.max(a))) if len(a) else None
def replay(root,out,arm,plan,exe,manifest,r,c,prior):
    private=root/'private';master=root/'input/packets';stage=root/('released-'+arm)
    stage.mkdir(mode=0o750);os.chown(stage,0,grp.getgrnam('map-bench').gr_gid);stage.chmod(0o550)
    srcrows=[x.split() for x in (master/'packets.txt').read_text().splitlines()];require(len(srcrows)==59,'source packet count')
    stamps=[int(x[1]) for x in srcrows];require(all(b>a for a,b in zip(stamps,stamps[1:])),'source order')
    spec=dict(map_frame='prior_map',child_frame='imu',schema_version='map-observation-v0.1-offline',clock_domain='dataset_local_lio_state_stamp')
    expected=prior[arm];require(len(expected)==59,'reference to earlier candidate')
    cmd=['sudo','-u','map-bench','--','env','-i','HOME=/home/map-bench','PATH=/usr/bin:/bin',str(exe),str(root/'input/map.pcd'),str(stage),str(root/'input/frozen-tracking-seed.txt'),'gravity_stream','-']
    q=queue.Queue();completed=[];header=[];release={};sha_by_ns={}
    out.mkdir(parents=True,exist_ok=True)
    with (out/'matcher.stderr.log').open('w') as err,(out/'matcher-stream-stdout.csv').open('w') as trace,(out/'receipt-clock.jsonl').open('w') as clocks:
        begin=time.monotonic_ns()
        proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1)
        def reader():
            try:
                for line in proc.stdout:
                    at=time.monotonic_ns();trace.write(line);trace.flush()
                    clocks.write(json.dumps({'wall_monotonic_ns':str(at),'line_prefix':line.split(',')[0]})+'\n');clocks.flush()
                    q.put((at,line.rstrip('\n')))
            finally:q.put((time.monotonic_ns(),None))
        t=threading.Thread(target=reader,daemon=True);t.start()
        try:
            ready,line=q.get(timeout=60);require(line is not None and line.startswith('stamp_ns,accepted,'),'matcher not ready')
            header=next(csv.reader([line]));origin=time.monotonic_ns();first=stamps[0]
            for i,row in enumerate(srcrows):
                n=stamps[i];due=origin+n-first
                while True:
                    left=(due-time.monotonic_ns())/1e9
                    if left<=0:break
                    time.sleep(min(left,.01))
                require(proc.poll() is None,'stream worker exited before send')
                name=row[0]
                if i in plan['missing_indices']:name='-';sha_by_ns[n]=None
                else:
                    source=master/name
                    require(Path(name).name==name,'unsafe packet name')
                    sha_by_ns[n]=digest(source);require(sha_by_ns[n]==expected[i]['source_cloud_sha256'],'same real cloud')
                    os.link(source,stage/name)
                # Release includes file visibility and complete source-state line.
                release[n]=time.monotonic_ns()
                require(release[n]>=due,'future release')
                proc.stdin.write(' '.join([name,*row[1:]])+'\n');proc.stdin.flush()
                while True:
                    try:item=q.get_nowait()
                    except queue.Empty:break
                    require(item[1] is not None,'worker ended early')
                    completed.append(item)
            proc.stdin.close()
            while len(completed)<len(stamps):
                item=q.get(timeout=30);require(item[1] is not None,'worker ended early')
                completed.append(item)
            end,last=q.get(timeout=30);require(last is None,'unexpected extra worker output');require(proc.wait(timeout=20)==0,'worker failed')
        finally:
            if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
    write(out/'release-clock.json',dict(origin_monotonic_ns=str(origin),first_source_ns=str(first),records=[{'source_ns':str(n),'release_wall_monotonic_ns':str(x),'receipt_wall_monotonic_ns':str(completed[i][0])} for i,(n,x) in enumerate(release.items())]))
    require(len(completed)==59,'worker result count')
    gate=Gate(c,enable_diagnostic=True);seed_approval=read(private/'startup-approval.json')
    # Frozen seed used solely to isolate tracking; B3-B startup result evaluated separately.
    approval=stamps[4]+50000000;gate.approve(seed_approval,approval,stamps[4])
    prior_errors=[];violations=[];latencies=[];post_accepted_latency=[];queue_depth=0;statuses=collections.Counter();matches=0;timely=0;rows=[];events=[]
    for i,(done,line) in enumerate(completed):
        row=dict(zip(header,next(csv.reader([line]))));require(len(row)==len(header),'CSV field count')
        n=int(row['stamp_ns']);require(n==stamps[i] and done>=release[n],'output order/causality')
        delivery=first+done-origin;pub=first+release[n]-origin
        age=delivery-n;processing=done-release[n];latencies.append(age/1e6)
        queue_depth=max(queue_depth,sum(t<=done for t in release.values())-i)
        current=record(row,n,sha_by_ns[n],manifest,spec)
        ref=expected[i];require(current['stamp_ns']==ref['stamp_ns'] and current['source_cloud_sha256']==ref['source_cloud_sha256'],'source identity changed')
        if current['observation_valid']!=ref['observation_valid'] or current['reason']!=ref['reason']:
            violations.append(dict(index=i,stamp_ns=str(n),type='historical_gate_change',actual=current['reason'],expected=ref['reason']))
        if current['observation_valid']:
            matches+=1
            if ref['observation_valid']:
                a=current['measurement'];b=ref['measurement'];dp=math.dist(a['position_m'],b['position_m']);da=float((Rotation.from_quat(a['orientation_xyzw']).inv()*Rotation.from_quat(b['orientation_xyzw'])).magnitude()*180/math.pi)
                prior_errors.append((dp,da))
                if dp>r['candidate_regression_max_m'] or da>r['candidate_regression_max_deg']:
                    violations.append(dict(index=i,stamp_ns=str(n),type='historical_candidate_delta',delta_m=dp,delta_deg=da,actual=a,expected=b))
            if i>=5:post_accepted_latency.append(age/1e6)
        decision=gate.process(current,delivery,n);status=decision['reason'];statuses[status]+=1
        if status=='diagnostic_pose':
            require(i>=5 and current['observation_valid'] and age<=r['tracking_age_ns'] and decision['hf_eligible'] is False,'age or startup violation');timely+=1
        if i in plan['missing_indices']:require(not current['observation_valid'] and current['measurement'] is None,'missing cloud accepted')
        rows.append(row)
        events.append(dict(source_ns=str(n),release_ns=str(pub),receipt_ns=str(delivery),age_ns=age,worker_roundtrip_ns=processing,release_lateness_ns=pub-n,gate_status=status,record=current,diagnostic_candidate=decision['pose'],hf_eligible=False))
    with (out/'matcher.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=header);w.writeheader();w.writerows(rows)
    with (out/'measured-observations.jsonl').open('w') as f:
        for x in events:f.write(json.dumps(x,allow_nan=False)+'\n')
    expected_count=matches==plan['expected_matches'] and len(post_accepted_latency)==matches-5
    fraction=timely/len(post_accepted_latency) if post_accepted_latency else 0.
    write(out/'historical-regression.json',dict(pass_screen=not violations and expected_count,violations=violations,expected_count_pass=expected_count))
    return dict(records=59,actual_matches=matches,post_startup_match_count=len(post_accepted_latency),timely_diagnostic_poses=timely,age_pass_fraction=fraction,runtime_age_screen_pass=fraction>=r['tracking_age_pass_fraction_min'],gate_statuses=dict(statuses),map_load_and_worker_ready_s=(ready-begin)/1e9,wall_completion_s=(end-origin)/1e9,source_duration_s=(stamps[-1]-first)/1e9,all_receipt_age_ms=distribution(latencies),accepted_post_startup_age_ms=distribution(post_accepted_latency),worker_roundtrip_ms=distribution([x['worker_roundtrip_ns']/1e6 for x in events]),release_lateness_ms=distribution([x['release_lateness_ns']/1e6 for x in events]),max_inflight_packets=queue_depth,regression_max_m=max((x[0] for x in prior_errors),default=None),regression_max_deg=max((x[1] for x in prior_errors),default=None),historical_regression_pass=not violations and expected_count,historical_violations=violations,source_stamp_exact=True,seed_preapproved=True,hf_factors=0)
def pose_delta(a,b,prefix):
    keys=['x','y','z','qx','qy','qz','qw'];x=[float(a[prefix+k]) for k in keys];y=[float(b[prefix+k]) for k in keys]
    return math.dist(x[:3],y[:3]),float((Rotation.from_quat(x[3:]).inv()*Rotation.from_quat(y[3:])).magnitude()*180/math.pi)
def compare(a,b,r):
    aa=list(csv.DictReader(a.open()));bb=list(csv.DictReader(b.open()))
    require(len(aa)==len(bb)==59,'batch/stream count')
    rows=[];violations=[]
    for i,(x,y) in enumerate(zip(aa,bb)):
        require(x['stamp_ns']==y['stamp_ns'],'batch/stream stamp')
        gate=all(x[k]==y[k] for k in ('accepted','reason','candidate_valid','pre_geometry_accept','observation_valid'))
        dp,da=pose_delta(x,y,'');sp,sa=pose_delta(x,y,'state_')
        d=dict(index=i,stamp_ns=x['stamp_ns'],gate_identical=gate,candidate_delta_m=dp,candidate_delta_deg=da,state_delta_m=sp,state_delta_deg=sa)
        rows.append(d)
        if not gate or max(dp,sp)>r['candidate_regression_max_m'] or max(da,sa)>r['candidate_regression_max_deg']:violations.append(d)
    return dict(pass_screen=not violations,max_candidate_m=max(x['candidate_delta_m'] for x in rows),max_candidate_deg=max(x['candidate_delta_deg'] for x in rows),max_state_m=max(x['state_delta_m'] for x in rows),max_state_deg=max(x['state_delta_deg'] for x in rows),violations=violations,rows=rows)
def batch(root,out,arm,plan,exe,label):
    master=root/'input/packets';stage=root/('batch-'+arm);gid=grp.getgrnam('map-bench').gr_gid
    if not stage.exists():
        stage.mkdir();os.chown(stage,0,gid);stage.chmod(0o550)
        rows=[]
        for i,line in enumerate((master/'packets.txt').read_text().splitlines()):
            row=line.split();name=row[0]
            if i in plan['missing_indices']:name='-'
            else:os.link(master/name,stage/name)
            rows.append(' '.join([name,*row[1:]]))
        path=stage/'packets.txt';path.write_text('\n'.join(rows)+'\n');os.chown(path,0,gid);path.chmod(0o440)
    result=root/'results'/(arm+'-'+label+'.csv')
    with (out/(arm+'-'+label+'.log')).open('w') as log:
        subprocess.run(['sudo','-u','map-bench','--','env','-i','HOME=/home/map-bench','PATH=/usr/bin:/bin',str(exe),str(root/'input/map.pcd'),str(stage),str(root/'input/frozen-tracking-seed.txt'),'gravity',str(result)],stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
    target=out/arm/(label+'.csv');target.parent.mkdir(exist_ok=True);shutil.copyfile(result,target);target.chmod(0o600);result.unlink()
    return target
def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--exe',type=Path,required=True);p.add_argument('--original',type=Path,required=True);a=p.parse_args()
    root=a.root;out=a.out;r=read(HERE/'a2c0b3b-request.json');c=read(HERE/'a2c0a-request.json');private=root/'private';manifest=read(out/'map_manifest.json')
    prior=collections.defaultdict(list)
    for l in (private/'prior-observations.jsonl').read_text().splitlines():
        x=json.loads(l);prior[x['arm']].append(x['record'])
    batches={}
    for arm,plan in r['tracking_arms'].items():
        original=batch(root,out,arm,plan,a.original,'original-batch')
        adapter=batch(root,out,arm,plan,a.exe,'adapter-batch')
        batches[arm]=(original,adapter)
        # Prevent the paced stream worker from accessing batch inputs or results.
        (root/('batch-'+arm)).chmod(0o500)
    master=root/'input/packets';master.chmod(0o500)
    subprocess.run(['sudo','-u','map-bench','--','test','!','-x',str(master)],check=True)
    subprocess.run(['sudo','-u','map-bench','--','test','!','-x',str(private)],check=True)
    results={}
    for arm,plan in r['tracking_arms'].items():
        result=replay(root,out/arm,arm,plan,a.exe,manifest,r,c,prior)
        original,adapter=batches[arm]
        c0=compare(original,adapter,r);c1=compare(adapter,out/arm/'matcher.csv',r)
        write(out/arm/'batch-stream-regression.json',dict(original_vs_adapter_batch=c0,adapter_batch_vs_stream=c1))
        result['original_vs_adapter_batch']={k:v for k,v in c0.items() if k!='rows'}
        result['adapter_batch_vs_stream']={k:v for k,v in c1.items() if k!='rows'}
        results[arm]=result
        # Evidence needs to remain readable by the runner after comparison.
        original.chmod(0o644);adapter.chmod(0o644)
        print(json.dumps({arm:{k:v for k,v in result.items() if k!='historical_violations'}}),flush=True)
    same=all(x['original_vs_adapter_batch']['pass_screen'] and x['adapter_batch_vs_stream']['pass_screen'] for x in results.values())
    historical=all(x['historical_regression_pass'] for x in results.values())
    age=all(x['runtime_age_screen_pass'] for x in results.values())
    classification='stream_or_adapter_regression' if not same else 'historical_environment_or_matcher_reproducibility' if not historical else 'equivalent'
    qual=dict(experiment_id='V2-P1-07-A2-C0-B3-B1-R',prior_run=50963581994,job='tracking',diagnostic_complete=True,online_matcher_executed=True,causal_scan_release=True,same_runner_batch_stream_pass=same,historical_candidate_regression_pass=historical,runtime_age_screen_pass=age,classification=classification,arms=results,age_limit_ns=r['tracking_age_ns'],startup_seed_preapproved=True,actual_receipt_wall_clock_paced_replay=True,hf_launched=False,independent_ground_truth=False,covariance_qualified=False,gnss_enabled=False,promotion=False)
    write(out/'qualification.json',qual);print(json.dumps(qual),flush=True)
    require(same and historical,'candidate regression retained; do not promote')
if __name__=='__main__':main()
