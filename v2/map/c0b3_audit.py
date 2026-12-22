"""Native factor evidence and paired trajectory diagnostics, never independent accuracy."""
import csv,json,math,sys,pathlib
import numpy as np
from c0a_prepare import read,write
from map_bridge_gate import require
p=pathlib.Path(sys.argv[1]);inp=pathlib.Path(sys.argv[2]);receipt=read(inp/'source-receipt.json');r=receipt['request']
origin=int(receipt['source_imu_audit']['first_header_ns'])
def rt(n):return 1.+(int(n)-origin)*1e-9
def absns(t):return origin+round((float(t)-1)*1e9)
def load_pose(path,sep=','):
    rows={}
    for s in path.read_text().splitlines():
        if s.startswith('stamp_ns'):continue
        n,*vals=s.split(sep) if sep==',' else s.split()
        a=np.array(list(map(float,vals)),dtype=float);n=int(n)
        require(len(a)==7 and np.isfinite(a).all() and abs(np.linalg.norm(a[3:])-1)<.002,'pose finite/norm')
        require(not rows or n>next(reversed(rows)),'pose order')
        rows[n]=a
    return rows
def diff(a,b):
    return float(np.linalg.norm(a[:3]-b[:3])),float(math.degrees(2*math.acos(min(1,abs(np.dot(a[3:],b[3:]))))))
def stat(v):
    a=np.array(v);return dict(rms=float(np.sqrt(np.mean(a*a))),p95=float(np.percentile(a,95)),max=float(np.max(a)))
def stats(d):return dict(position_m=stat([x[0] for x in d]),angle_deg=stat([x[1] for x in d]))
def association(diag,expected):
    require(len(diag)==len(expected),'factor count')
    require(all(v[3]=='buffered' and abs(float(v[5]))<=r['association_bound_s']+1e-9 for v in diag),'strict time association')
    require([absns(v[2]) for v in diag]==expected,'native factor source times')
    return max((abs(float(v[5])) for v in diag),default=0.)
local=load_pose(inp/'local.txt',' ');expected_lio=[n for n in local if n>int(receipt['approval_time_ns'])]
clean=load_pose(inp/'clean.txt',' ');drop=load_pose(inp/'drop.txt',' ');arms={};tracks={};opts={}
for arm,plan in r['arms'].items():
    d=p/arm;lines=(d/'native.log').read_text().splitlines()
    def rec(tag):return [l.split(',') for l in lines if l.startswith(tag+',')]
    res=rec('C0B3_RESULT');require(len(res)==1 and res[0][1]==arm,'native result absent')
    _,_,ticks,nl,nm,np_,no,lastopt,init= res[0];ticks,nl,nm,np_,no,lastopt,init=map(int,(ticks,nl,nm,np_,no,lastopt,init))
    require(ticks==12017 and nl==len(expected_lio)==540 and nm==plan['observations'],'input count')
    require(int(receipt['approval_time_ns'])<=init<=int(receipt['approval_time_ns'])+11000000,'init causal')
    expected_map=list(load_pose(inp/(arm+'.txt'),' '))
    ds=list(csv.DictReader((d/'dispatch.csv').open()))
    require(all(50000000<=int(x['delivery_ns'])-int(x['source_ns'])<=61000000 for x in ds),'delivery bound')
    require([int(x['source_ns']) for x in ds if x['type']=='lio']==expected_lio and [int(x['source_ns']) for x in ds if x['type']=='map']==expected_map,'dispatch time audit')
    diag=rec('HF_DIAG_FACTOR');require(not any(x[1].startswith('GNSS') for x in diag),'GNSS isolation')
    lmax=association([v for v in diag if v[1]=='LioAbsolute'],expected_lio)
    mmax=association([v for v in diag if v[1]=='MapAbsolute'],expected_map)
    mf=rec('HF_C0B_MAP');require(len(mf)==nm and all(v[1]=='buffered' and v[4:]==['1','1'] and abs(float(v[2])-float(v[3]))<=.025000001 for v in mf),'map fixed world state-factor audit')
    require([absns(v[2]) for v in mf]==expected_map,'map factor stamps')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(v[-1]=='1' for v in up),'native optimization failure')
    if expected_map:require(any(absns(v[1])>=expected_map[-1] for v in up),'no subsequent native update after final map')
    track=load_pose(d/'propagated.csv');opt=load_pose(d/'optimized.csv')
    require(len(track)==np_ and len(opt)==no and next(reversed(opt))==lastopt,'state trace counts')
    require(lastopt>next(reversed(local))-250000000,'optimized tail incomplete')
    step=stats([diff(a,b) for a,b in zip(list(track.values())[:-1],list(track.values())[1:])])
    stable=step['position_m']['max']<=r['limits']['max_imu_step_m'] and step['angle_deg']['max']<=r['limits']['max_imu_step_deg']
    t=np.array(list(track),dtype=np.int64)
    # Compare causal propagated output at the first IMU tick at/after clean candidate stamp.
    agreement=[]
    for n,x in clean.items():
        i=int(np.searchsorted(t,n));require(i<len(t) and 0<=int(t[i])-n<=11000000,'candidate state match')
        agreement.append(diff(track[int(t[i])],x))
    arms[arm]=dict(lio_buffered=nl,map_buffered=nm,map_single_state_factors=len(mf),max_lio_association_s=lmax,max_map_association_s=mmax,native_updates=len(up),propagated_samples=np_,optimized_samples=no,last_optimized_ns=str(lastopt),init_ns=str(init),imu_step=step,continuity_screen_pass=stable,map_candidate_agreement=stats(agreement),final_pose=track[next(reversed(track))].tolist())
    tracks[arm]=track;opts[arm]=opt
pairs={}
for arm in ('clean','drop'):
    a,b=tracks['map_off'],tracks[arm];times=sorted(a.keys()&b.keys());require(len(times)>10000,'paired coverage')
    pairs['map_off_vs_'+arm]=dict(common_stamps=len(times),delta=stats([diff(a[n],b[n]) for n in times]),final_delta=list(diff(a[times[-1]],b[times[-1]])))
missing=sorted(clean.keys()-drop.keys());require(len(missing)==10,'drop receipt')
a,b=tracks['clean'],tracks['drop'];times=sorted(a.keys()&b.keys())
interval=[n for n in times if missing[0]<=n<=missing[-1]+1000000000];post=[n for n in times if n>missing[-1]+1000000000]
pairs['clean_vs_drop']=dict(first_missing_ns=str(missing[0]),last_missing_ns=str(missing[-1]),during_missing_span=stats([diff(a[n],b[n]) for n in interval]),after_missing_span=stats([diff(a[n],b[n]) for n in post]) if post else None,final_delta=list(diff(a[times[-1]],b[times[-1]])))

# Check separate DDS receipts and compare actual state at identical source stamps with B2 direct API.
prior=pathlib.Path(sys.argv[3]);req=read(pathlib.Path(__file__).resolve().parent/'a2c0b3-request.json')
transports={};baseline={}
for arm,plan in r['arms'].items():
    t=read(p/arm/'transport.json');require(t['output_roundtrip_exact'] and t['imu_acked']==12017 and t['lio_acked']==581,'DDS receipt')
    require(t['propagated']==arms[arm]['propagated_samples'] and t['optimized']==arms[arm]['optimized_samples'],'DDS state coverage')
    require(sorted(t['negative_rejections'])==sorted(req['expected_negative_rejections'] if arm=='clean' else []),'negative gate')
    transports[arm]=t
    for kind,a in [('propagated',tracks[arm]),('optimized',opts[arm])]:
        b=load_pose(prior/arm/(kind+'.csv'));times=sorted(a.keys()&b.keys())
        require(len(times)>(10000 if kind=='propagated' else 20),'B2 paired coverage')
        d=stats([diff(a[n],b[n]) for n in times])
        baseline.setdefault(arm,{})[kind]=dict(common_stamps=len(times),delta=d,final_delta=list(diff(a[times[-1]],b[times[-1]])))
stable=all(a['continuity_screen_pass'] for a in arms.values())
equiv=all(d['propagated']['delta']['position_m']['rms']<=req['native_equivalence_screen_m_rms'] and d['propagated']['delta']['angle_deg']['rms']<=req['native_equivalence_screen_deg_rms'] for d in baseline.values())
q=dict(experiment_id=req['experiment_id'],real_sensor_frozen_map_diagnostic_complete=True,native_factor_delivery_pass=True,continuity_screen_pass=stable,native_api_equivalence_screen_pass=equiv,diagnostic_pass=stable and equiv,arms=arms,paired_deltas=pairs,transport=transports,b2_native_comparison=baseline,source_receipt_sha256=__import__('hashlib').sha256((inp/'source-receipt.json').read_bytes()).hexdigest(),independent_ground_truth=False,online_matcher=False,ros_sensor_to_hf_end_to_end=True,live_startup=False,covariance_qualified=False,gnss_enabled=False,profile_b_qualified=False,promotion=False)
write(p/'qualification.json',q);print(json.dumps(q),flush=True)
require(stable and equiv,'continuity or native equivalence screen exceeded; do not promote')
