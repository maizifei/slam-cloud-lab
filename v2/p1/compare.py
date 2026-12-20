#!/usr/bin/env python3
"""Compare compatibility on common epochs; do not align away global changes."""
import csv, json, sys, hashlib, math
from pathlib import Path
import numpy as np
import yaml

def load(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def eventkey(s):return round(float(s)*1000)
def keyed(rows):
    d={}
    for r in rows:
        k=eventkey(r['timestamp'])
        if k in d:raise ValueError(f'duplicate timestamp {k}')
        d[k]=r
    return d
def readcsv(p):
    with p.open() as f:return list(csv.DictReader(f))
def jaccard(a,b):
    return len(set(a)&set(b))/max(1,len(set(a)|set(b)))
def distribution(a):
    return {'rms':float(np.sqrt(np.mean(a*a))), 'p95':float(np.percentile(a,95)), 'peak':float(np.max(a))}
def trajectory(a,b):
    x,y=[np.loadtxt(p,ndmin=2) for p in (a,b)]
    for z in (x,y):
        assert z.shape[1]==8 and len(z)>10 and np.isfinite(z).all() and np.all(np.diff(z[:,0])>0)
    n=np.searchsorted(y[:,0],x[:,0]);i=np.clip(n,1,len(y)-1)
    left=i-1;right=i
    good=(x[:,0]>=y[0,0])&(x[:,0]<=y[-1,0])&((y[right,0]-y[left,0])<=.25)
    t=x[good,0]
    assert len(t)>10
    diff=x[good,1:4]-np.column_stack([np.interp(t,y[:,0],y[:,j]) for j in range(1,4)])
    return dict(**distribution(np.linalg.norm(diff,axis=1)),matched=int(len(t)),overlap=float(len(t)/max(len(x),len(y))),legacy_rows=len(x),shared_rows=len(y))
def assoc(p,name):
    d={};bad=0;observed=0
    with p.open(errors='replace') as f:
        for line in f:
            if 'HF_E2BR_ASSOC,' in line:
                f,t,key,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
                observed+=1
                passed=int(ok)==1 and math.isfinite(float(dt)) and abs(float(dt))<=.025000001 and float(g)==.025
                if not passed:bad+=1
                if f==name:d[eventkey(t)]=(passed,float(dt) if passed else None)
            elif 'HF_DIAG_FACTOR,' in line and name=='OEM7_position':
                f,t,status,*tail=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
                if f!=name:continue
                observed+=1
                passed=status=='buffered' and len(tail)==2 and math.isfinite(float(tail[1])) and abs(float(tail[1]))<=.0250001
                if not passed:bad+=1
                d[eventkey(t)]=(passed,None)
    return d,observed,bad
def main(base,dataset,same_version=False):
    req=load(base/'resolved-plan.json')
    cfg=next(r for r in req['replays'] if r['dataset']==dataset)
    lim=req['compatibility_limits'];a,b=[base/k for k in ('legacy','shared')]
    report={'experiment_id':'V2-P1-04-I2-REPEAT' if same_version else req['experiment_id'],'comparison_kind':'cross-run same frozen legacy' if same_version else 'legacy/shared candidate','dataset':dataset,'protocol':cfg,'limits':lim,'promotion':False}
    checks={}
    try:
        params=[yaml.safe_load((x/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters'] for x in (a,b)]
        for p in params:p['adapter'].pop('output_dir')
        checks['explicit_profile']=(all('gnss_gate_profile' not in p['adapter'] for p in params) if same_version else params[1]['adapter'].pop('gnss_gate_profile')==cfg['profile'])
        checks['all_other_parameters_equal']=params[0]==params[1] and params[0]['adapter']['gnss_quality_mode']=='recovery'
        qa,qb=[keyed(readcsv(x/'gnss_quality.csv')) for x in (a,b)]
        common=set(qa)&set(qb);assert common
        same=sum(all(qa[k][s]==qb[k][s] for s in ('accepted','reason','state')) for k in common)/len(common)
        sig=[]
        for k in common:
            if qa[k]['accepted']!='1' or qb[k]['accepted']!='1':continue
            for col in ('sigma_x','sigma_y','sigma_z'):
                x,y=float(qa[k][col]),float(qb[k][col])
                assert math.isfinite(x) and math.isfinite(y) and x>0 and y>0
                sig.append(abs(y-x)/max(abs(x),1e-9))
        assert sig
        report['gate']={'legacy_epochs':len(qa),'shared_epochs':len(qb),'common':len(common),'epoch_jaccard':jaccard(qa,qb),'decision_agreement':same,'sigma_relative':distribution(np.array(sig))}
        checks['gate_epochs']=report['gate']['epoch_jaccard']>=lim['min_gate_epoch_jaccard']
        checks['decisions']=same>=lim['min_decision_agreement']
        checks['sigma']=report['gate']['sigma_relative']['p95']<=lim['max_sigma_relative_p95']
        events=[keyed(r for r in readcsv(x/'events.csv') if r['event']=='gnss_submitted') for x in (a,b)]
        assert all(events)
        report['submitted']={'legacy':len(events[0]),'shared':len(events[1]),'jaccard':jaccard(*events)}
        checks['submitted']=report['submitted']['jaccard']>=lim['min_submitted_epoch_jaccard']
        name='OEM7_position' if dataset=='i2nav-robot' else 'GNSS_fixed'
        assoc_a,assoc_b=[assoc(x/'hf.log',name) for x in (a,b)]
        report['association']={'scope':name,'legacy_observed':assoc_a[1],'shared_observed':assoc_b[1],'legacy_rejected':assoc_a[2],'shared_rejected':assoc_b[2],'epochs_jaccard':jaccard(assoc_a[0],assoc_b[0])}
        checks['association_observed']=all(x[0] for x in (assoc_a,assoc_b))
        if dataset=='i2nav-robot':
            checks['association']=checks['association_observed'] and abs(assoc_a[2]-assoc_b[2])<=2 and all(x[2]/max(x[1],1)<=.01 for x in (assoc_a,assoc_b)) and report['association']['epochs_jaccard']>=lim['min_submitted_epoch_jaccard']
        else:
            checks['association']=checks['association_observed'] and assoc_a[2]==assoc_b[2]==0 and report['association']['epochs_jaccard']>=lim['min_submitted_epoch_jaccard']
        if dataset!='i2nav-robot':
            diag={}
            for arm,x in [('legacy',a),('shared',b)]:
                counts={}
                with (x/'hf.log').open(errors='replace') as f:
                    for line in f:
                        if 'HF_DIAG_FACTOR,' not in line:continue
                        factor,t,status,*tail=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
                        if factor not in ('LioAbsolute','GNSS_fixed'):continue
                        counts[(factor,status)]=counts.get((factor,status),0)+1
                diag[arm]={f'{factor}:{status}':n for (factor,status),n in counts.items()}
            report['buffered_factors']=diag
            checks['actual_buffered_factors']=all(all(v.get(f'{f}:buffered',0)>0 and not v.get(f'{f}:association_rejected',0) and not v.get(f'{f}:buffer_rejected',0) for f in ('LioAbsolute','GNSS_fixed')) for v in diag.values())
        report['trajectories']={n:trajectory(a/n,b/n) for n in ('lio_local.tum','hf_local.tum','traj_online.txt')}
        global_=report['trajectories']['traj_online.txt']
        checks['overlap']=all(v['overlap']>=lim['min_trajectory_overlap'] for v in report['trajectories'].values())
        checks['global_delta']=global_['rms']<=lim['max_global_delta_rms_m'] and global_['p95']<=lim['max_global_delta_p95_m'] and global_['peak']<=lim['max_global_delta_peak_m']
        report['summaries']={arm:load(x/'adapter_summary.json') for arm,x in [('legacy',a),('shared',b)]}
        if dataset=='i2nav-robot':
            report['source_reference_metrics']={arm:load(x/'accuracy.json') for arm,x in [('legacy',a),('shared',b)]}
            # Runtime gates already enforced by frozen runner.
        else:checks['exact_sensor_delivery']=load(base/'sensor_delivery_audit.json')['all_pass']
    except Exception as e:
        report['error']=f'{type(e).__name__}: {e}'
    report['checks']=checks
    report['compatibility_pass']='error' not in report and bool(checks) and all(checks.values())
    (base/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report['compatibility_pass'] else 2
if __name__=='__main__':sys.exit(main(Path(sys.argv[1]),sys.argv[2]))
