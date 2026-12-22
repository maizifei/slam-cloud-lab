"""Audit actual concurrent search, live stream receipts, native factors and DDS output."""
import csv,json,math,pathlib,sys
import numpy as np
from scipy.spatial.transform import Rotation
from c0a_prepare import read,write,require,digest
from map_observation_contract import record
HERE=pathlib.Path(__file__).resolve().parent
p=pathlib.Path(sys.argv[1]);inp=pathlib.Path(sys.argv[2]);root=pathlib.Path(sys.argv[3]);arm=sys.argv[4];d=p/arm
r=read(HERE/'a2c0b3c2-request.json');s=read(inp/'live-receipt.json');origin=int(s['origin_ns']);boot=int(s['bootstrap_ns']);ref=int(s['bootstrap_source_ns'])
def absns(x):return origin+round((float(x)-1)*1e9)
def load(path,space=False):
    a={}
    for line in path.read_text().splitlines():
        if line.startswith('stamp_ns'):continue
        n,*v=line.split() if space else line.split(',');n=int(n);x=np.array(list(map(float,v)))
        require(len(x)==7 and np.isfinite(x).all() and abs(np.linalg.norm(x[3:])-1)<.002,'pose data');require(not a or n>next(reversed(a)),'pose order');a[n]=x
    return a
def compose(a,b):
    R=Rotation.from_quat(a[3:]);return np.r_[a[:3]+R.apply(b[:3]),(R*Rotation.from_quat(b[3:])).as_quat()]
def diff(a,b):return float(np.linalg.norm(a[:3]-b[:3])),float(math.degrees((Rotation.from_quat(a[3:]).inv()*Rotation.from_quat(b[3:])).magnitude()))
def stats(rows):
    x=np.array(rows);require(len(x)>0,'empty comparison');return dict(position_rms_m=float(np.sqrt(np.mean(x[:,0]**2))),position_max_m=float(x[:,0].max()),angle_rms_deg=float(np.sqrt(np.mean(x[:,1]**2))),angle_max_deg=float(x[:,1].max()))
def dist(v):
    return dict(count=len(v),min=float(min(v)),median=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v))) if v else None
events=[json.loads(l) for l in (d/'live-events.jsonl').read_text().splitlines()]
def tag(name):return [v for v in events if v['type']==name]
def one(name):
    a=tag(name);require(len(a)==1,'expected one '+name);return a[0]
start=one('clock_origin');wall0=int(start['wall_ns']);require(int(start['source_ns'])==origin,'clock origin')
def sw(w):return origin+int(w)-wall0
if arm=='map_off':
    require(len(events)==1,'no startup or matching events in map-off')
    local=load(inp/'local.txt',True);a=load(d/'propagated.csv');o=load(d/'optimized.csv')
    require(not load(d/'map_world.csv') and not load(d/'registration.csv') and not read(d/'delivered.json'),'map-off has no map output or factors')
    lines=(d/'native.log').read_text().splitlines()
    def rec(t):return [l.split(',') for l in lines if l.startswith(t+',')]
    resn=rec('C0LIVE_RESULT');require(len(resn)==1,'native result receipt');ticks,nl,nm,np_,no,lastopt,init,reg,ng,history=map(int,resn[0][2:])
    require(ticks==s['imu_count'] and nl==s['expected_native_lio_count'] and nm==reg==ng==history==0 and 0<=init-boot<=s['max_imu_tick_ns'],'native baseline counts/init')
    require(len(rec('C0LIVE_INIT'))==1 and not rec('C0LIVE_REGISTER') and not rec('HF_C0B_MAP'),'one local initialization only')
    diag=rec('HF_DIAG_FACTOR');require(not any(x[1].startswith('GNSS') or x[1]=='MapAbsolute' for x in diag),'no GNSS or map factors')
    expected_lio=[n for n in local if n>boot];lf=[x for x in diag if x[1]=='LioAbsolute']
    require([absns(x[2]) for x in lf]==expected_lio and all(x[3]=='buffered' and abs(float(x[5]))<=r['max_association_s']+1e-9 for x in lf),'native LIO association')
    ld=list(csv.DictReader((d/'dispatch.csv').open()))
    require(all(x['type']=='lio' for x in ld) and digest(''.join(f"{x['source_ns']},{x['delivery_ns']}\n" for x in ld).encode())==s['expected_dispatch_sha256'],'exact baseline dispatch')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up) and lastopt>next(reversed(local))-250000000,'optimizer/tail')
    step=stats([diff(x,y) for x,y in zip(list(a.values())[:-1],list(a.values())[1:])])
    require(step['position_max_m']<=r['max_imu_step_m'] and step['angle_max_deg']<=r['max_imu_step_deg'],'continuity')
    transport=read(d/'transport.json')
    require(transport['output_roundtrip_exact'] and transport['imu_acked']==ticks and transport['lio_acked']==s['local_count'] and transport['propagated']==np_==len(a) and transport['optimized']==no==len(o) and transport['global_samples']==0,'DDS roundtrip')
    q=dict(experiment_id=r['experiment_id'],arm=arm,diagnostic_complete=True,diagnostic_pass=True,map_factors=0,gnss_enabled=False,real_dds_hf=True,local_init_ns=str(init),local_continuity=step,local_samples=np_,native_updates=len(up),transport=transport,promotion=False)
    write(p/'live-runtime-qualification.json',q);print(json.dumps(q),flush=True);sys.exit(0)
require(arm=='clean','known arm')
launch=one('startup_launch');startup=one('startup_receipt');regq=one('registration');reg=int(regq['source_ns']);approved=int(startup['approved_wall_ns'])
prewarm=one('matcher_prewarm');ready=one('matcher_ready');require(prewarm['map_only'] and int(prewarm['wall_ns'])<=int(ready['wall_ns'])<wall0,'map-only prewarm before sensor clock')
local=load(inp/'local.txt',True);rows=[l.split() for l in (root/'input/packets/packets.txt').read_text().splitlines()];packet={int(x[1]):x[0] for x in rows};require(len(packet)==s['dense_count'] and list(packet)[4]==ref,'packet lock')
require(int(launch['source_ns'])==ref and sw(launch['wall_ns'])>=ref+r['local_delivery_ns'] and int(launch['wall_ns'])<=int(startup['begin_wall_ns'])<=int(startup['search_done_wall_ns'])<=approved<=int(regq['wall_ns']),'actual startup causality')
require(sw(approved)==int(regq['actual_available_source_ns']) and 0<=reg-sw(approved)<=s['max_imu_tick_ns'],'registration source time')
q=read(d/'yaw-search.json');approval=read(d/'startup-approval.json');seed=(d/'approved-seed.txt').read_bytes()
require(q['startup_screen_pass'] and approval==startup['receipt'] and approval['approved'] and digest(seed)==approval['approved_seed_sha256']==read(HERE/'a2c0a-request.json')['startup_seed_sha256'],'fresh actually approved seed')
require(q['startup_stamps_ns']==list(packet)[:5] and q['candidates_evaluated']>3000,'only five startup scans')
require(q['map_sha256']==read(p/'map_manifest.json')['map_sha256'] and digest((root/'input/startup/packets.txt').read_bytes())==q['packet_manifest_sha256'],'search input lock')
# Transform independently from actual approved pose and first startup LIO.
sv=list(map(float,seed.split()));first=local[next(iter(packet))];R=Rotation.from_quat(first[3:]).as_matrix();yaw=math.degrees(math.atan2(R[1,0],R[0,0]));rot=Rotation.from_euler('z',sv[5]-yaw,degrees=True);pos=np.array(sv[:3])-rot.apply(first[:3]);mo=np.r_[pos,rot.as_quat()]
require(diff(mo,regq['map_odom'])[0]<1e-9 and diff(mo,regq['map_odom'])[1]<1e-7,'fresh seed gauge')
released=tag('scan_released');withheld=tag('scan_withheld');results=tag('matcher_result');decisions=tag('map_decision')
rel={int(x['source_ns']):x for x in released};wh={int(x['source_ns']):x for x in withheld};res={int(x['source_ns']):x for x in results};decs={int(x['source_ns']):x for x in decisions}
require(len(rel)==len(released) and len(wh)==len(withheld) and set(rel).isdisjoint(wh) and set(rel)|set(wh)==set(packet),'every input accounted once')
require(set(res)==set(rel)==set(decs) and len(res)==len(results) and len(decs)==len(decisions),'one result and disposition per released scan')
require(all(n>reg and int(x['sensor_delivery_ns'])>=n+r['local_delivery_ns'] and sw(x['release_wall_ns'])>=int(x['sensor_delivery_ns']) for n,x in rel.items()),'only causal fresh released scans')
require(all((x['reason']=='startup_withheld' and n<=reg) or (x['reason']=='busy_drop' and n>reg) for n,x in wh.items()),'no silent packet drop')
require(all(int(b['release_wall_ns'])>=int(res[int(a['source_ns'])]['receipt_wall_ns']) for a,b in zip(released,released[1:])),'at most one inflight')
mstart=one('matcher_start');firstn=int(mstart['source_ns']);firstmap=compose(mo,local[firstn]);fy=Rotation.from_quat(firstmap[3:]).as_matrix();seed_expected=np.r_[firstmap[:3],0,0,math.degrees(math.atan2(fy[1,0],fy[0,0]))]
require(firstn==next(iter(rel)) and np.max(np.abs(seed_expected-mstart['seed']))<1e-8,'first fresh scan seed not stale prior pose')
require(int(regq['wall_ns'])<=int(mstart['wall_ns'])<=int(rel[firstn]['release_wall_ns']) and sw(mstart['wall_ns'])>=firstn+r['local_delivery_ns'],'deferred seed only after actual fresh source')
manifest=read(p/'map_manifest.json');hashes=read(p/'dense-packet-source.json')['cloud_sha256'];spec=dict(map_frame='prior_map',child_frame='imu',schema_version='map-observation-v0.1-offline',clock_domain='dataset_local_lio_state_stamp')
raw=list(csv.DictReader((d/'matcher-stream.csv').open()));require([int(x['stamp_ns']) for x in raw]==list(rel),'raw matcher rows')
for row in raw:
    n=int(row['stamp_ns']);x=rel[n];y=res[n];h=hashes[packet[n]]
    require(x['source_cloud_sha256']==h and digest((root/'live-released'/packet[n]).read_bytes())==h and int(y['receipt_wall_ns'])>=int(x['release_wall_ns']),'released cloud and receipt')
    require(record(row,n,h,manifest,spec)==y['record'],'raw result record')
delivered=read(d/'delivered.json');expected=[int(x['source_ns']) for x in delivered]
require(expected==[n for n,x in decs.items() if x['reason']=='diagnostic_pose'],'actual factor delivery receipt')
for x in delivered:
    n=int(x['source_ns']);t=int(x['delivery_ns'])
    require(n>reg and int(x['release_wall_ns'])==int(rel[n]['release_wall_ns']) and int(x['receipt_wall_ns'])==int(res[n]['receipt_wall_ns']),'delivered source identity')
    require(sw(x['receipt_wall_ns'])<=t and t-n<=r['max_age_ns'] and 0<=sw(x['publish_wall_ns'])-n<=r['max_age_ns'] and int(x['ack_wall_ns'])>=int(x['publish_wall_ns']),'no stale/future map delivery')
    require(res[n]['record']['observation_valid'] and int(x['latest_lio_ns'])>=n,'exact history candidate')
require(all(x['reason'] in ('diagnostic_pose','matcher_rejected','stale_wall_or_sensor','tail_withheld') for x in decisions),'explicit disposition')
lines=(d/'native.log').read_text().splitlines()
def rec(t):return [l.split(',') for l in lines if l.startswith(t+',')]
resn=rec('C0LIVE_RESULT');require(len(resn)==1,'native result receipt');ticks,nl,nm,np_,no,lastopt,init,registered,ng,history=map(int,resn[0][2:])
require(ticks==s['imu_count'] and nl==s['expected_native_lio_count'] and nm==len(expected) and init>=boot and init-boot<=s['max_imu_tick_ns'] and registered==reg,'native counts/init')
require(len(rec('C0LIVE_INIT'))==len(rec('C0LIVE_REGISTER'))==1,'single local and global initialization')
expected_lio=[n for n in local if n>boot]
def assoc(rows,expected):
    require([absns(v[2]) for v in rows]==expected,'native factor stamp/count')
    require(all(v[3]=='buffered' and abs(float(v[5]))<=r['max_association_s']+1e-9 for v in rows),'association')
    return max((abs(float(v[5])) for v in rows),default=0.)
diag=rec('HF_DIAG_FACTOR');require(not any(x[1].startswith('GNSS') for x in diag),'GNSS isolation');lmax=assoc([x for x in diag if x[1]=='LioAbsolute'],expected_lio);mmax=assoc([x for x in diag if x[1]=='MapAbsolute'],expected)
mf=rec('HF_C0B_MAP');require(len(mf)==nm and [absns(x[2]) for x in mf]==expected and all(x[1]=='buffered' and x[4:]==['1','1'] and abs(float(x[2])-float(x[3]))<=.025000001 for x in mf),'fixed X(k) map')
dispatch=list(csv.DictReader((d/'dispatch.csv').open()));md=[x for x in dispatch if x['type']=='map'];ld=[x for x in dispatch if x['type']=='lio']
require([int(x['source_ns']) for x in ld]==expected_lio and digest(''.join(f"{x['source_ns']},{x['delivery_ns']}\n" for x in ld).encode())==s['expected_dispatch_sha256'],'LIO dispatch')
require([(x['source_ns'],x['delivery_ns']) for x in md]==[(x['source_ns'],x['delivery_ns']) for x in delivered],'native actual dispatch')
up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up) and lastopt>next(reversed(local))-250000000,'optimizer/tail')
if expected:require(any(absns(x[1])>=expected[-1] for x in up),'update after final map')
a=load(d/'propagated.csv');b=load(d/'map_world.csv');o=load(d/'optimized.csv');g=load(d/'registration.csv')
require(len(a)==np_ and len(b)==ng and len(o)==no and list(g)==[reg] and list(b)==[n for n in a if n>=reg],'no retrospective global publication')
tf=stats([diff(compose(g[reg],a[n]),b[n]) for n in b]);require(tf['position_max_m']<1e-8 and tf['angle_max_deg']<1e-4 and diff(g[reg],mo)[0]<1e-9,'global transform')
step=stats([diff(x,y) for x,y in zip(list(a.values())[:-1],list(a.values())[1:])]);require(step['position_max_m']<=r['max_imu_step_m'] and step['angle_max_deg']<=r['max_imu_step_deg'],'continuity')
transport=read(d/'transport.json');require(transport['output_roundtrip_exact'] and transport['imu_acked']==s['imu_count'] and transport['lio_acked']==s['local_count'] and transport['propagated']==np_ and transport['optimized']==no and transport['global_samples']==ng,'DDS roundtrip')
require(history==sum(x['source_ns']!=x['latest_lio_ns'] for x in delivered),'history count')
post=sum(n>reg for n in packet);valid=sum(x['record']['observation_valid'] for x in results)
geometry=valid/post if post else 0.;timely=nm/valid if valid else 0.
screen=post>=r['min_postapproval_packets'] and geometry>=r['min_geometric_accept_fraction'] and timely>=r['min_timely_accept_fraction']
out=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,diagnostic_pass=True,geometry_timing_screen_pass=screen,simultaneous_live_matcher=True,map_only_prewarm=True,prewarm_wall_ms=(int(ready['wall_ns'])-int(prewarm['wall_ns']))*1e-6,live_startup_search=True,real_dds_hf=True,frontend_tapes_replayed=True,gnss_enabled=False,independent_truth=False,covariance_qualified=False,promotion=False,causal_late_registration_pass=True,history_fixed_factor_pass=True,baseline_equivalence_pass=None,local_continuity=step,global_transform_consistency=tf,local_init_ns=str(init),actual_search_wall_s=(int(startup['search_done_wall_ns'])-int(startup['begin_wall_ns']))*1e-9,actual_approval_wall_s=(approved-int(startup['begin_wall_ns']))*1e-9,first_scan_to_registration_s=(reg-next(iter(packet)))*1e-9,registration_ns=str(reg),postapproval_packets=post,actual_match_attempts=len(rel),geometry_valid=valid,map_factors=nm,nonlatest_factors=history,geometry_accept_fraction=geometry,timely_accept_fraction=timely,actual_worker_receipt_age_ms=dist([(sw(x['receipt_wall_ns'])-int(x['source_ns']))*1e-6 for x in results]),actual_publish_age_ms=dist([(sw(x['publish_wall_ns'])-int(x['source_ns']))*1e-6 for x in delivered]),actual_ack_age_ms=dist([(sw(x['ack_wall_ns'])-int(x['source_ns']))*1e-6 for x in delivered]),native_sensor_delivery_age_ms=dist([(int(x['delivery_ns'])-int(x['source_ns']))*1e-6 for x in delivered]),native_updates=len(up),max_map_association_s=mmax,max_lio_association_s=lmax,local_samples=np_,global_samples=ng,transport=transport)
write(p/'live-runtime-qualification.json',out);print(json.dumps(out),flush=True)
