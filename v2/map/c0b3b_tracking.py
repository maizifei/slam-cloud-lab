"""Causal 1x pointcloud replay into continuously resident C1 matcher.
The unprivileged worker gets only released PCD hardlinks and source-state lines.
Actual receipt wall time is measured in the dispatcher; no simulated 50ms delivery.
Not a ROS/HF run. The age gate below is an evaluator replay of the current contract.
"""
import argparse,collections,csv,grp,json,math,os,queue,subprocess,threading,time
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
    with (out/'matcher.stderr.log').open('w') as err:
        begin=time.monotonic_ns()
        proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1)
        def reader():
            try:
                for line in proc.stdout:q.put((time.monotonic_ns(),line.rstrip('\n')))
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
    require(len(completed)==59,'worker result count')
    gate=Gate(c,enable_diagnostic=True);seed_approval=read(private/'startup-approval.json')
    # Frozen seed used solely to isolate tracking; B3-B startup result evaluated separately.
    approval=stamps[4]+50000000;gate.approve(seed_approval,approval,stamps[4])
    prior_errors=[];latencies=[];post_accepted_latency=[];queue_depth=0;statuses=collections.Counter();matches=0;timely=0;rows=[];events=[]
    for i,(done,line) in enumerate(completed):
        row=dict(zip(header,next(csv.reader([line]))));require(len(row)==len(header),'CSV field count')
        n=int(row['stamp_ns']);require(n==stamps[i] and done>=release[n],'output order/causality')
        delivery=first+done-origin;pub=first+release[n]-origin
        age=delivery-n;processing=done-release[n];latencies.append(age/1e6)
        queue_depth=max(queue_depth,sum(t<=done for t in release.values())-i)
        current=record(row,n,sha_by_ns[n],manifest,spec)
        ref=expected[i];require(current['stamp_ns']==ref['stamp_ns'] and current['observation_valid']==ref['observation_valid'] and current['reason']==ref['reason'] and current['source_cloud_sha256']==ref['source_cloud_sha256'],'prior observation gate changed')
        if current['observation_valid']:
            matches+=1
            a=current['measurement'];b=ref['measurement'];dp=math.dist(a['position_m'],b['position_m']);da=float((Rotation.from_quat(a['orientation_xyzw']).inv()*Rotation.from_quat(b['orientation_xyzw'])).magnitude()*180/math.pi)
            prior_errors.append((dp,da));require(dp<=r['candidate_regression_max_m'] and da<=r['candidate_regression_max_deg'],'candidate regression')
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
    require(matches==plan['expected_matches'] and len(post_accepted_latency)==matches-5,'expected matches')
    fraction=timely/(matches-5)
    return dict(records=59,actual_matches=matches,post_startup_match_count=matches-5,timely_diagnostic_poses=timely,age_pass_fraction=fraction,runtime_age_screen_pass=fraction>=r['tracking_age_pass_fraction_min'],gate_statuses=dict(statuses),map_load_and_worker_ready_s=(ready-begin)/1e9,wall_completion_s=(end-origin)/1e9,source_duration_s=(stamps[-1]-first)/1e9,all_receipt_age_ms=distribution(latencies),accepted_post_startup_age_ms=distribution(post_accepted_latency),worker_roundtrip_ms=distribution([x['worker_roundtrip_ns']/1e6 for x in events]),release_lateness_ms=distribution([x['release_lateness_ns']/1e6 for x in events]),max_inflight_packets=queue_depth,regression_max_m=max(x[0] for x in prior_errors),regression_max_deg=max(x[1] for x in prior_errors),source_stamp_exact=True,seed_preapproved=True,hf_factors=0)
def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--exe',type=Path,required=True);a=p.parse_args()
    root=a.root;out=a.out;r=read(HERE/'a2c0b3b-request.json');c=read(HERE/'a2c0a-request.json');private=root/'private';manifest=read(out/'map_manifest.json')
    prior=collections.defaultdict(list)
    for l in (private/'prior-observations.jsonl').read_text().splitlines():
        x=json.loads(l);prior[x['arm']].append(x['record'])
    master=root/'input/packets';master.chmod(0o500)
    # Master packet directory and historical candidate files are unreadable to worker.
    subprocess.run(['sudo','-u','map-bench','--','test','!','-x',str(master)],check=True)
    subprocess.run(['sudo','-u','map-bench','--','test','!','-x',str(private)],check=True)
    results={}
    for arm,plan in r['tracking_arms'].items():
        results[arm]=replay(root,out/arm,arm,plan,a.exe,manifest,r,c,prior)
        print(json.dumps({arm:results[arm]}),flush=True)
    qual=dict(experiment_id=r['experiment_id'],job='tracking',diagnostic_complete=True,online_matcher_executed=True,causal_scan_release=True,candidate_regression_pass=True,runtime_age_screen_pass=all(a['runtime_age_screen_pass'] for a in results.values()),arms=results,age_limit_ns=r['tracking_age_ns'],startup_seed_preapproved=True,actual_receipt_wall_clock_paced_replay=True,map_observation_bridge_live=False,hf_launched=False,independent_ground_truth=False,covariance_qualified=False,gnss_enabled=False,promotion=False)
    write(out/'qualification.json',qual);print(json.dumps(qual),flush=True)
if __name__=='__main__':main()
