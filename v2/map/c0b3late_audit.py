"""Late registration: prove local world never reset and global output only when approved."""
import csv,math,pathlib,sys
import numpy as np
from c0a_prepare import read,write,require
p=pathlib.Path(sys.argv[1]);inp=pathlib.Path(sys.argv[2]);prior=pathlib.Path(sys.argv[3])
receipt=read(inp/'late-receipt.json');r=read(pathlib.Path(__file__).with_name('a2c0b3late-request.json'))
approval=int(receipt['first_map_approval_source_lower_bound_ns']);boot=int(receipt['independent_static_local_bootstrap_ns']);origin=int(receipt['origin_ns'])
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
local=load(inp/'local.txt',True);expected_lio=[n for n in local if n>boot];require(len(expected_lio)==540,'local source count')
clean=load(inp/'late-clean.txt',True);base=load(prior/'b2-propagated.csv')
arms={};tracks={};mapped={}
for arm in ('map_off','clean'):
    d=p/arm;lines=(d/'native.log').read_text().splitlines()
    def rec(tag):return [l.split(',') for l in lines if l.startswith(tag+',')]
    res=rec('C0LATE_RESULT');require(len(res)==1 and res[0][1]==arm,'result')
    ticks,nl,nm,np_,nmap,no,lastopt,init,reg=map(int,res[0][2:])
    require(ticks==12017 and nl==540 and nm==(30 if arm=='clean' else 0),'native counts')
    require(boot<=init<=boot+11000000 and approval<=reg<=approval+11000000,'causal events')
    require(len(rec('C0LATE_LOCAL_INIT'))==1 and len(rec('C0LATE_REGISTER'))==1,'single bootstrap and registration')
    a=load(d/'local_world.csv');b=load(d/'map_world.csv');o=load(d/'optimized_local.csv');gauge=load(d/'registration.csv')
    require(len(gauge)==1 and list(gauge)==[reg] and len(a)==np_ and len(b)==nmap and len(o)==no,'output counts')
    transform=gauge[reg];require(list(b)==[n for n in a if n>=reg],'no preapproval global state emission')
    require(all(n>=approval for n in b),'no global output before approval')
    tf=stats([diff(compose(transform,a[n]),b[n]) for n in b]);require(tf['position_max_m']<1e-8 and tf['angle_max_deg']<1e-4,'output transform')
    step=stats([diff(x,y) for x,y in zip(list(a.values())[:-1],list(a.values())[1:])]);require(step['position_max_m']<=.5 and step['angle_max_deg']<=10,'local continuity')
    prev=max(n for n in a if n<reg);registration_step=diff(a[prev],a[reg])
    expected=list(clean) if arm=='clean' else []
    diag=rec('HF_DIAG_FACTOR');require(not any(x[1].startswith('GNSS') for x in diag),'GNSS')
    lmax=assoc([x for x in diag if x[1]=='LioAbsolute'],expected_lio);mmax=assoc([x for x in diag if x[1]=='MapAbsolute'],expected)
    mf=rec('HF_C0B_MAP');require(len(mf)==nm and [absns(x[2]) for x in mf]==expected and all(x[1]=='buffered' and x[4:]==['1','1'] for x in mf),'fixed world single state map factors')
    require(all(n>approval for n in expected),'no preapproval map factors')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up) and lastopt>next(reversed(local))-250000000,'optimizer/tail')
    if expected:require(any(absns(x[1])>=expected[-1] for x in up),'no update after final map')
    dispatch=list(csv.DictReader((d/'dispatch.csv').open()))
    require([int(x['source_ns']) for x in dispatch if x['type']=='lio']==expected_lio and [int(x['source_ns']) for x in dispatch if x['type']=='map']==expected and all(50000000<=int(x['delivery_ns'])-int(x['source_ns'])<=61000000 for x in dispatch),'dispatch stamp/age')
    times=sorted(set(a)&set(base));require(len(times)>10000,'B2 stamp coverage')
    equiv=stats([diff(compose(transform,a[n]),base[n]) for n in times])
    tt=np.array(list(b),dtype=np.int64);agreement=[]
    for n,v in clean.items():
        i=int(np.searchsorted(tt,n));require(i<len(tt) and int(tt[i])-n<=11000000,'map source association output')
        agreement.append(diff(b[int(tt[i])],v))
    arms[arm]=dict(local_init_ns=str(init),map_registration_ns=str(reg),local_samples=np_,global_samples=nmap,optimized_samples=no,lio_buffered=nl,map_buffered=nm,native_updates=len(up),max_lio_association_s=lmax,max_map_association_s=mmax,local_continuity=step,registration_local_step_m=registration_step[0],registration_local_step_deg=registration_step[1],map_output_transform_consistency=tf,b2_map_off_gauge_comparison=equiv,map_candidate_agreement=stats(agreement),first_global_output_ns=str(next(iter(b))),map_history_before_approval_used_as_factor=False)
    tracks[arm]=a;mapped[arm]=b
a,b=tracks['map_off'],tracks['clean'];times=sorted(a.keys()&b.keys());pre=[n for n in times if n<approval];post=[n for n in times if n>=approval]
before=stats([diff(a[n],b[n]) for n in pre]);after=stats([diff(a[n],b[n]) for n in post])
z=arms['map_off']['b2_map_off_gauge_comparison'];equiv=all(x['position_rms_m']<=r['map_off_equivalence_rms_m'] and x['angle_rms_deg']<=r['map_off_equivalence_rms_deg'] for x in (z,before))
q=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,local_first_native_pass=True,late_registration_causal_pass=True,no_reset_and_no_preapproval_global_output=True,post_approval_fixed_world_factor_pass=True,baseline_gauge_equivalence_pass=equiv,diagnostic_pass=equiv,arms=arms,paired_local_before_registration=before,paired_local_after_registration=after,actual_approval_is_source_time_lower_bound=True,tracking_candidates_delivery_simulated=True,actual_ros_consumer=False,online_matcher=False,independent_truth=False,covariance_qualified=False,gnss_enabled=False,promotion=False)
write(p/'qualification.json',q);print(q,flush=True);require(equiv,'local first gauge equivalence screen failed')
