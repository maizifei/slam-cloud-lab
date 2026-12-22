"""Reproduce frozen actual receipt schedule; consumer gets only DDS, never this tape."""
import argparse, pathlib, os, subprocess, json, bisect, collections, math
from c0a_prepare import read,write,archive,member,digest,REQ as GATE
from map_bridge_gate import require,Gate
HERE=pathlib.Path(__file__).resolve().parent
REQ=HERE/'a2c0b3delay-request.json'
def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=pathlib.Path,required=True);p.add_argument('--prior',type=pathlib.Path,required=True);p.add_argument('--archives',type=pathlib.Path);a=p.parse_args()
    r=read(REQ);gcfg=read(GATE);a.prior.mkdir(parents=True,exist_ok=True)
    def get(k):
        s=r[k]
        if a.archives:return a.archives/(str(s['id'])+'.zip')
        f=a.prior/(k+'.zip')
        with f.open('wb') as out:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{s['id']}/zip"],stdout=out,check=True)
        return f
    with archive(r['native_compact'],get('native_compact')) as c,archive(r['native_raw'],get('native_raw')) as z:
        require(all(member(c,n)==member(z,n) for n in c.namelist()),'native compact/raw mismatch')
        q=member(c,'qualification.json');require(digest(q)==r['native_qualification_sha256'],'native qual')
        nq=json.loads(q);require(nq['diagnostic_pass'] and nq['no_reset_and_no_preapproval_global_output'] and not nq['promotion'],'native gate')
        source=member(c,'source-receipt.json');s=json.loads(source)
        require(s['source_receipt']==read(a.fixture/'source-receipt.json'),'same B2 sensor source')
        require(s['first_map_approval_source_lower_bound_ns']==r['approval_source_lower_bound_ns'],'approval lock')
        (a.prior/'native-qualification.json').write_bytes(q)
        (a.prior/'native-source.json').write_bytes(source)
        for arm in ('map_off','clean'):
            d=a.prior/arm;d.mkdir(exist_ok=True)
            for f in ('local_world.csv','map_world.csv','optimized_local.csv','registration.csv'):(d/f).write_bytes(member(z,arm+'/'+f))
    approval=int(r['approval_source_lower_bound_ns']);boot=int(s['independent_static_local_bootstrap_ns']);ref=int(s['local_seed_reference_ns'])
    local={int(x.split()[0]):list(map(float,x.split()[1:])) for x in (a.fixture/'local.txt').read_text().splitlines()}
    imu=[int(l.split()[0]) for l in (a.fixture/'imu.txt').read_text().splitlines()]
    def tick(n):
        k=bisect.bisect_left(imu,n);require(k<len(imu) and imu[k]-n<=r['max_imu_tick_ns'],'IMU schedule coverage');return imu[k]
    reg=tick(approval);require(int(nq['arms']['clean']['map_registration_ns'])==reg,'same native registration tick')
    require(ref+50000000==boot and ref in local,'bootstrap')
    startup=read(a.fixture/'startup.json');require(startup['receipt']['approved_seed_sha256']==gcfg['startup_seed_sha256'],'seed lock')
    expected=collections.defaultdict(list)
    for l in (a.fixture/'records.jsonl').read_text().splitlines():
        x=json.loads(l);expected[x['arm']].append(x['record'])
    with archive(r['tracking_compact'],get('tracking_compact')) as c,archive(r['tracking_raw'],get('tracking_raw')) as z:
        require(all(member(c,n)==member(z,n) for n in c.namelist()),'tracking compact/raw mismatch')
        q=member(c,'qualification.json');require(digest(q)==r['tracking_qualification_sha256'],'tracking qualification lock')
        tq=json.loads(q);require(tq['same_runner_batch_stream_pass'] and tq['historical_candidate_regression_pass'] and tq['runtime_age_screen_pass'] and not tq['promotion'],'tracking gates')
        (a.prior/'tracking-qualification.json').write_bytes(q)
        measured={}
        for src in ('clean','drop'):
            events=[json.loads(l) for l in member(z,src+'/measured-observations.jsonl').splitlines()]
            require(len(events)==59 and len(expected[src])==59,'event count')
            clock=json.loads(member(z,src+'/release-clock.json'));orig=int(clock['origin_monotonic_ns']);first=int(clock['first_source_ns'])
            require(len(clock['records'])==59,'clock receipt count')
            for x,y,cl in zip(events,expected[src],clock['records']):
                rec=x['record'];n=int(x['source_ns']);ready=int(x['receipt_ns']);release=int(x['release_ns'])
                require(n==int(y['stamp_ns'])==int(rec['stamp_ns'])==int(cl['source_ns']) and n in local,'source time identity')
                require(ready==first+int(cl['receipt_wall_monotonic_ns'])-orig and release==first+int(cl['release_wall_monotonic_ns'])-orig,'raw receipt clock conversion')
                require(0<=release-n<=ready-n<=r['max_age_ns'] and x['age_ns']==ready-n and x['hf_eligible'] is False,'observed timing')
                require(rec['source_cloud_sha256']==y['source_cloud_sha256'] and rec['observation_valid']==y['observation_valid'] and rec['reason']==y['reason'],'record provenance')
                if rec['observation_valid']:
                    aa=rec['measurement'];bb=y['measurement']
                    dp=math.dist(aa['position_m'],bb['position_m']);da=math.degrees(2*math.acos(min(1,abs(sum(i*j for i,j in zip(aa['orientation_xyzw'],bb['orientation_xyzw']))))))
                    require(dp<=.001 and da<=.01,'historical candidate mismatch')
            measured[src]=events
        plans={}
        for arm,plan in r['arms'].items():
            events=[];counts=collections.Counter();suppressed=[];factors=[];history_needed=0
            g=Gate(gcfg,enable_diagnostic=True)
            for i,x in enumerate(measured[plan['source']]):
                n=int(x['source_ns']);receipt=int(x['receipt_ns']);due=tick(max(receipt,n+50000000))
                if arm=='map_off' and n>reg:continue
                if i in plan.get('suppress_indices',[]):
                    require(n>reg and x['record']['observation_valid'],'blackout must be after approval, valid match');suppressed.append(str(n));continue
                if due>=reg and g.approved_at is None:g.approve(startup['receipt'],reg,ref)
                result=g.process(x['record'],due,n);why=result['reason'];counts[why]+=1
                require(why in ('startup_withheld','diagnostic_pose','matcher_rejected'),'timed gate '+why)
                if why=='diagnostic_pose':
                    require(n>reg and due>=receipt and due-n<=r['max_age_ns'],'post approval age')
                    factors.append(str(n));history_needed+=int(any(n<k and k+50000000<=due for k in local))
                events.append(dict(index=i,source_ns=str(n),measured_receipt_ns=str(receipt),delivery_tick_ns=str(due),record=x['record'],expected_status=why))
            require(len(factors)==plan['map_factors'] and len(suppressed)==len(plan.get('suppress_indices',[])),'arm expected')
            require(arm=='map_off' or history_needed>0,'history test does not exercise nonlatest')
            (a.fixture/(arm+'-timed.jsonl')).write_text(''.join(json.dumps(x,allow_nan=False)+'\n' for x in events))
            plans[arm]=dict(statuses=dict(counts),factor_stamps=factors,suppressed_source_ns=suppressed,history_required_count=history_needed,events=len(events))
    result=dict(experiment_id=r['experiment_id'],source_receipt_sha256=digest((a.fixture/'source-receipt.json').read_bytes()),prior_tracking_qualification_sha256=r['tracking_qualification_sha256'],prior_native_qualification_sha256=r['native_qualification_sha256'],origin_ns=s['origin_ns'],bootstrap_ns=str(boot),bootstrap_source_ns=str(ref),actual_approval_lower_bound_ns=str(approval),registration_tick_ns=str(reg),local_count=len(local),imu_count=len(imu),arms=plans,delivery_mode='recorded measured receipt replay rounded up to IMU tick; rejected missing scans wait for matching LIO state',simultaneous_live_matcher=False,gnss_enabled=False,promotion=False)
    write(a.fixture/'timed-receipt.json',result);print(json.dumps(result),flush=True)
if __name__=='__main__':main()
