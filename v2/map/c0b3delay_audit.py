"""Actual DDS/native receipts audit; measured timing replay, not independent truth or simultaneous live matcher."""
import csv,json,math,pathlib,sys
import numpy as np
from c0a_prepare import read,write,require
p=pathlib.Path(sys.argv[1]);inp=pathlib.Path(sys.argv[2]);prior=pathlib.Path(sys.argv[3])
receipt=read(inp/'timed-receipt.json');r=read(pathlib.Path(__file__).with_name('a2c0b3delay-request.json'))
origin=int(receipt['origin_ns']);boot=int(receipt['bootstrap_ns']);reg=int(receipt['registration_tick_ns']);approval=int(receipt['actual_approval_lower_bound_ns'])
def absns(x):return origin+round((float(x)-1)*1e9)
def load(path,space=False):
    a={}
    for line in path.read_text().splitlines():
        if line.startswith('stamp_ns'):continue
        n,*v=line.split() if space else line.split(',');n=int(n);x=np.array(list(map(float,v)))
        require(len(x)==7 and np.isfinite(x).all() and abs(np.linalg.norm(x[3:])-1)<.002,'pose data')
        require(not a or n>next(reversed(a)),'pose stamp order');a[n]=x
    return a
def qmul(a,b):return np.r_[a[3]*b[:3]+b[3]*a[:3]+np.cross(a[:3],b[:3]),a[3]*b[3]-np.dot(a[:3],b[:3])]
def qrot(q,v):return qmul(qmul(q,np.r_[v,0]),q*np.array([-1,-1,-1,1]))[:3]
def compose(a,b):return np.r_[a[:3]+qrot(a[3:],b[:3]),qmul(a[3:],b[3:])]
def diff(a,b):return float(np.linalg.norm(a[:3]-b[:3])),float(math.degrees(2*math.acos(min(1,abs(np.dot(a[3:],b[3:])/(np.linalg.norm(a[3:])*np.linalg.norm(b[3:])))))))
def stats(rows):
    x=np.array(rows);require(len(x)>0,'no comparison samples')
    return dict(position_rms_m=float(np.sqrt(np.mean(x[:,0]**2))),position_max_m=float(x[:,0].max()),angle_rms_deg=float(np.sqrt(np.mean(x[:,1]**2))),angle_max_deg=float(x[:,1].max()))
def assoc(rows,expected):
    require([absns(v[2]) for v in rows]==expected,'native factor stamp/count')
    require(all(v[3]=='buffered' and abs(float(v[5]))<=r['max_association_s']+1e-9 for v in rows),'association')
    return max((abs(float(v[5])) for v in rows),default=0.)
def comparable(a,b,minimum=1):
    ts=sorted(a.keys()&b.keys());require(len(ts)>=minimum,'paired coverage')
    return dict(common_stamps=len(ts),**stats([diff(a[n],b[n]) for n in ts]))
local=load(inp/'local.txt',True);expected_lio=[n for n in local if n>boot];require(len(expected_lio)==540,'LIO count')
clean_events=[json.loads(l) for l in (inp/'clean-timed.jsonl').read_text().splitlines()];clean={}
for x in clean_events:
    if x['expected_status']=='diagnostic_pose':
        m=x['record']['measurement'];clean[int(x['source_ns'])]=np.array(m['position_m']+m['orientation_xyzw'])
arms={};tracks={};mapped={}
for arm,plan in r['arms'].items():
    d=p/arm;lines=(d/'native.log').read_text().splitlines()
    def rec(tag):return [l.split(',') for l in lines if l.startswith(tag+',')]
    res=rec('C0DELAY_RESULT');require(len(res)==1 and res[0][1]==arm,'result')
    ticks,nl,nm,np_,no,lastopt,init,registered,ng,history=map(int,res[0][2:])
    require(ticks==12017 and nl==540 and nm==plan['map_factors'],'native counts')
    require(boot<=init<=boot+r['max_imu_tick_ns'] and registered==reg,'init and registration causal times')
    require(len(rec('C0DELAY_INIT'))==1 and len(rec('C0DELAY_REGISTER'))==1,'single bootstrap and registration')
    a=load(d/'propagated.csv');b=load(d/'map_world.csv');o=load(d/'optimized.csv');gauge=load(d/'registration.csv')
    require(len(gauge)==1 and list(gauge)==[reg] and len(a)==np_ and len(b)==ng and len(o)==no,'state trace counts')
    transform=gauge[reg];require(list(b)==[n for n in a if n>=reg] and min(b)==reg,'no preapproval global states')
    tf=stats([diff(compose(transform,a[n]),b[n]) for n in b]);require(tf['position_max_m']<1e-8 and tf['angle_max_deg']<1e-4,'output transform')
    old_gauge=load(prior/'map_off'/'registration.csv')[reg];require(diff(transform,old_gauge)[0]<1e-8 and diff(transform,old_gauge)[1]<1e-4,'unchanged registration')
    step=stats([diff(x,y) for x,y in zip(list(a.values())[:-1],list(a.values())[1:])])
    require(step['position_max_m']<=r['max_imu_step_m'] and step['angle_max_deg']<=r['max_imu_step_deg'],'local continuity')
    prev=max(n for n in a if n<reg);registration_step=diff(a[prev],a[reg])
    expected=list(map(int,receipt['arms'][arm]['factor_stamps']))
    diag=rec('HF_DIAG_FACTOR');require(not any(x[1].startswith('GNSS') for x in diag),'GNSS')
    lmax=assoc([x for x in diag if x[1]=='LioAbsolute'],expected_lio);mmax=assoc([x for x in diag if x[1]=='MapAbsolute'],expected)
    mf=rec('HF_C0B_MAP');require(len(mf)==nm and [absns(x[2]) for x in mf]==expected and all(x[1]=='buffered' and x[4:]==['1','1'] and abs(float(x[2])-float(x[3]))<=.025000001 for x in mf),'fixed world single-state map factors')
    require(all(n>reg for n in expected),'no preapproval map factors')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up) and lastopt>next(reversed(local))-250000000,'optimizer/tail')
    if expected:require(any(absns(x[1])>=expected[-1] for x in up),'no update after final map')
    dispatch=list(csv.DictReader((d/'dispatch.csv').open()))
    lds=[x for x in dispatch if x['type']=='lio'];mds=[x for x in dispatch if x['type']=='map']
    require([int(x['source_ns']) for x in lds]==expected_lio and all(50000000<=int(x['delivery_ns'])-int(x['source_ns'])<=61000000 for x in lds),'LIO dispatch')
    require([int(x['source_ns']) for x in mds]==expected,'map dispatch stamp')
    events=[json.loads(l) for l in (inp/(arm+'-timed.jsonl')).read_text().splitlines()]
    eth={int(x['source_ns']):x for x in events if x['expected_status']=='diagnostic_pose'}
    age=[]
    for x in mds:
        n=int(x['source_ns']);t=int(x['delivery_ns']);e=eth[n]
        require(t==int(e['delivery_tick_ns']) and t>=int(e['measured_receipt_ns']) and t-n<=r['max_age_ns'],'measured delayed factor dispatch')
        age.append((t-n)*1e-6)
    deliveries=read(d/'delivery.json')
    require(len(deliveries)==len(events) and all(x['source_ns']==y['source_ns'] and x['measured_receipt_ns']==y['measured_receipt_ns'] and x['delivery_ns']==y['delivery_tick_ns'] and x['reason']==y['expected_status'] for x,y in zip(deliveries,events)),'full ROS receipt schedule')
    t=read(d/'transport.json')
    require(t['output_roundtrip_exact'] and t['imu_acked']==12017 and t['lio_acked']==581 and t['propagated']==np_ and t['optimized']==no and t['global_samples']==ng,'DDS payload receipts')
    require(t['statuses']==receipt['arms'][arm]['statuses'] and t['history_used']==history==receipt['arms'][arm]['history_required_count'],'exact nonlatest historical states')
    require(sorted(t['negative_rejections'])==sorted(r['expected_negative_rejections'] if arm=='clean' else []),'negative gates')
    old=load(prior/('map_off' if arm=='map_off' else 'clean')/'local_world.csv')
    equiv=comparable(a,old,10000)
    # Compare all arms against same postapproval clean candidates; independent truth not available.
    ts=np.array(list(b),dtype=np.int64);agreement=[]
    for n,v in clean.items():
        idx=int(np.searchsorted(ts,n));require(idx<len(ts) and 0<=int(ts[idx])-n<=11000000,'candidate source association')
        agreement.append(diff(b[int(ts[idx])],v))
    arms[arm]=dict(local_init_ns=str(init),map_registration_ns=str(reg),local_samples=np_,global_samples=ng,optimized_samples=no,lio_buffered=nl,map_buffered=nm,native_updates=len(up),max_lio_association_s=lmax,max_map_association_s=mmax,nonlatest_history_factors=history,receipt_age_ms=dict(min=min(age),median=float(np.median(age)),p95=float(np.percentile(age,95)),max=max(age)) if age else None,local_continuity=step,registration_local_step_m=registration_step[0],registration_local_step_deg=registration_step[1],map_output_transform_consistency=tf,b3b2s_local_comparison=equiv,map_candidate_agreement=stats(agreement),transport=t)
    tracks[arm]=a;mapped[arm]=b
before={}
for arm in ('clean','postdrop'):
    ts=sorted(tracks['map_off'].keys()&tracks[arm].keys());pre=[n for n in ts if n<reg]
    before[arm]=stats([diff(tracks['map_off'][n],tracks[arm][n]) for n in pre])
base=arms['map_off']['b3b2s_local_comparison'];equiv=all(x['position_rms_m']<=r['map_off_equivalence_rms_m'] and x['angle_rms_deg']<=r['map_off_equivalence_rms_deg'] for x in [base,*before.values()])
black=list(map(int,receipt['arms']['postdrop']['suppressed_source_ns']))
require(len(black)==10,'blackout count')
resumed=min(n for n in map(int,receipt['arms']['postdrop']['factor_stamps']) if n>black[-1])
resume_event=next(x for x in (json.loads(l) for l in (inp/'postdrop-timed.jsonl').read_text().splitlines()) if int(x['source_ns'])==resumed)
resume_delivery=int(resume_event['delivery_tick_ns'])
a,b=tracks['clean'],tracks['postdrop'];ts=sorted(a.keys()&b.keys())
def span(times):return stats([diff(a[n],b[n]) for n in times])
blackout=dict(first_suppressed_source_ns=str(black[0]),last_suppressed_source_ns=str(black[-1]),first_resumed_source_ns=str(resumed),first_resumed_delivery_ns=str(resume_delivery),interruption_from_first_suppressed_to_resume_s=(resume_delivery-black[0])*1e-9,during=span([n for n in ts if black[0]<=n<resume_delivery]),after=span([n for n in ts if n>=resume_delivery]),final_delta=list(diff(a[ts[-1]],b[ts[-1]])))
q=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,actual_ros_consumer=True,measured_receipt_replay=True,actual_approval_is_source_time_lower_bound=True,simultaneous_live_matcher=False,historical_state_association_pass=True,local_first_causal_registration_pass=True,native_map_fixed_factor_pass=True,transport_negative_gate_pass=True,baseline_gauge_equivalence_pass=equiv,diagnostic_pass=equiv,arms=arms,paired_local_before_registration=before,postapproval_blackout=blackout,independent_truth=False,covariance_qualified=False,gnss_enabled=False,promotion=False)
write(p/'qualification.json',q);print(json.dumps(q),flush=True);require(equiv,'gauge equivalence screen failed')
