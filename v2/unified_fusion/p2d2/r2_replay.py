#!/usr/bin/env python3
"""D2-R2: reuse sealed R1 native sensor tapes and audit corrected factor admission."""
import collections,csv,json,math,sys
from pathlib import Path
import yaml
import replay as d2
HERE=Path(__file__).resolve().parent
LOCK=json.loads((HERE/'r2-tape-lock.json').read_text())

def prepare(src,dest,arm,scene):
    assert json.loads((src/'tape-lock.json').read_text())==LOCK['scenes'][scene]['tape_lock']
    d2.prepare(src,dest,arm)
    a=yaml.safe_load((dest/'adapter.yaml').read_text())
    a['/rtk_hf_estimator']['ros__parameters']['adapter']['standalone_max_sigma_m']=10.
    (dest/'adapter.yaml').write_text(yaml.safe_dump(a))

def audit(src,out,ref):
    try:
        d2.audit(src,out,ref)
    except AssertionError:
        if not (out/'report.json').is_file():raise
    r=json.loads((out/'report.json').read_text());d=out/'C00';s=r['summary']
    q,ts=d2.tape(src/'bag');pol=json.loads((d/'standalone_factor_policy.json').read_text())
    rows=list(csv.DictReader((d/'standalone_factor_admission.csv').open()))
    starts=list(csv.DictReader((d/'standalone_startup.csv').open()))
    t_lio={round(n/1000) for n in ts[d2.LIO]};t_gnss={round(n/1000) for n in ts.get(d2.GNSS,[])}
    epoch=lambda x:round(float(x)*1e6)
    contains=lambda bag,t:any(t+i in bag for i in (-1,0,1))
    cand=[];admitted=[];rejected=[];ok=True
    for row in rows:
        t=epoch(row['timestamp']);sigma=[float(row[k]) for k in ('sx','sy','sz')]
        eligible=all(math.isfinite(v) and 0<v<=pol['sigma_cap_m'] for v in sigma)
        ok &= row['decision']==('submit' if eligible else 'sigma_rejected') and contains(t_gnss,t)
        cand.append(t)
        (admitted if eligible else rejected).append(t)
    # Independently match actual buffered HF factors, not observation requests.
    buffered_gnss=[];buffered_lio=[];raw=[];first_key=None;cov_violation=False
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_DIAG_FACTOR,' in line:
            name,t,status,*_=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            if status=='buffered':
                if name=='GNSS_standalone':buffered_gnss.append(epoch(t))
                if name=='LioAbsolute':buffered_lio.append(epoch(t))
        if 'HF_E2BR_ASSOC,LioAbsolute,' in line:
            raw.append(epoch(line.split('HF_E2BR_ASSOC,',1)[1].split(',')[1]))
        if first_key is None and 'HF_C3_KEY,' in line:
            v=line.split('HF_C3_KEY,',1)[1].strip().split(',')
            first_key=float(v[3]) # first new graph key timestamp, independently logged by HF
        if 'GNSS_standalone covariance violated' in line:cov_violation=True
    first=s['standalone_first_graph_state_t'];first_local=float((d/'hf_local.tum').open().readline().split()[0])
    startup=[]
    starts_ok=True
    for row in starts:
        t=float(row['timestamp']);f=float(row['first_graph_state_t']);dt=float(row['delta_s']);u=epoch(t)
        starts_ok &= abs(f-first)<=1e-6 and abs(f-t-dt)<=1e-6 and dt>.025 and contains(t_lio,u) and u not in raw and u not in buffered_lio
        startup.append(u)
    r['checks'].update(
        explicit_standalone_units=pol==dict(rate_hz=1.,sigma_cap_m=10.,association_budget_s=.025,formal_admission=False),
        standalone_sigma_disposition=ok and len(cand)==len(set(cand))==s['standalone_factor_candidates'] and len(rejected)==s['standalone_sigma_rejected'] and len(admitted)==s['gnss_submitted'],
        actual_gnss_observation_epochs=collections.Counter(admitted)==collections.Counter(buffered_gnss) and not cov_violation,
        startup_graph_support=starts_ok and len(startup)==len(set(startup))==s['standalone_lio_pregraph_rejected'] and first_key is not None and abs(first-first_key)<=1e-6 and abs(first-first_local)<=1e-6
    )
    r.update(stage='P2-D2-R2',standalone_factor_policy=pol,standalone_factor_disposition=dict(candidates=len(cand),per_axis_sigma_cap_m=10.,sigma_rejected=len(rejected),sent=len(admitted),buffered=len(buffered_gnss),unknown_hf_covariance_rejection=cov_violation),startup_disposition=dict(first_graph_key=first_key,first_graph_state=first,first_local_state=first_local,rows=starts),passed=all(r['checks'].values()))
    d2.write(out/'report.json',r);print(json.dumps(r,indent=2),flush=True);assert r['passed'],r['checks']

if __name__=='__main__':
    action=sys.argv[1]
    if action=='prepare':prepare(Path(sys.argv[2]),Path(sys.argv[3]),sys.argv[4],sys.argv[5])
    elif action=='replay':d2.replay(*map(Path,sys.argv[2:4]))
    elif action=='audit':audit(*map(Path,sys.argv[2:5]))
    else:raise ValueError(action)
