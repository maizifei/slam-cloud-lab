#!/usr/bin/env python3
"""Compare actual same-runner legacy / candidate results. No alignment of global outputs."""
import collections,json,math,sys
from pathlib import Path
import numpy as np
import yaml
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'p1'))
from compare import readcsv,keyed,jaccard,distribution,trajectory

def read(p):return json.loads(p.read_text())
def params(p):
    return yaml.safe_load((p/'C00/adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
def agreement(a,b,fields):
    common=sorted(set(a)&set(b));assert common,'no common events'
    bad=[k for k in common if any(a[k][f]!=b[k][f] for f in fields)]
    first=bad[0] if bad else None
    return {'counts':[len(a),len(b)],'epoch_jaccard':jaccard(a,b),'agreement':1-len(bad)/len(common),
            'first_difference':None if first is None else {'unix_s':first/1000,'legacy':{f:a[first][f] for f in fields},'candidate':{f:b[first][f] for f in fields}}}
def factor_trace(p):
    factors={};raw=[];count=collections.Counter();selected={'LioAbsolute','GNSS_fixed'}
    for line in (p/'C00/hf.log').open(errors='replace'):
        if 'HF_DIAG_FACTOR,' in line:
            parts=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            if parts[0] not in selected:continue
            name,t,status,k,dt=parts;t=round(float(t)*1e6);i=count[name,t];count[name,t]+=1
            factors[name,t,i]=(status,float(k),float(dt))
        if 'HF_E2BR_ASSOC,' in line:
            parts=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            if parts[0] not in selected:continue
            _,_,k,dt,g,ok=parts;raw.append(int(ok)==1 and math.isfinite(float(k)) and abs(float(dt))<=.025000001 and float(g)==.025)
    assert raw and all(any(k[0]==n for k in factors) for n in selected)
    counts=collections.Counter(f'{k[0]}:{v[0]}' for k,v in factors.items())
    good=all(v[0]=='buffered' and math.isfinite(v[1]) and abs(v[2])<=.025000001 for v in factors.values()) and all(raw)
    return factors,dict(counts),good,len(raw)
def main(dataset):
    req=read(HERE/'request.json');cfg=req['cases'][dataset];lim=req['compatibility_limits']
    root=Path('evidence');a=root/'legacy';b=root/'native';out=root/'p2b-report.json'
    q={'stage':'V2 Unified P2-B','dataset':dataset,'sequence':cfg['sequence'],'profile':cfg['profile'],'promotion':False,'checks':{}}
    c=q['checks']
    try:
        aa,bb=params(a),params(b)
        for p in (aa,bb):p['adapter'].pop('output_dir')
        c['explicit_profile']=bb['adapter'].pop('gnss_gate_profile')==cfg['profile'] and 'gnss_gate_profile' not in aa['adapter']
        rate=cfg['gnss_rate_hz'];c['declared_rate']=bb['adapter'].pop('gnss_rate_hz')==aa['adapter'].pop('gnss_rate_hz',rate)==rate
        c['other_parameters_identical']=aa==bb
        p=read(b/'C00/unified_policy_receipt.json');fast=rate==10
        expected={'profile':cfg['profile'],'rate_hz':rate,'continuity_s':.25 if fast else 1.5,'hold_outage_s':.5 if fast else 1.5,'healthy_state_s':.1 if fast else 1.,'healthy_report_s':.3 if fast else 1.2,'gate_gap_s':.5 if fast else 1.5,'gate_step_s':.25 if fast else 1.5,'recovery_samples':10 if fast else 3,'recovery_duration_s':(.9 if fast else 2.)-1e-6,'factor_delay_s':.08}
        c['actual_cpp_policy']=p==expected;q['policy']=p
        ba,bc=[read(x/'runtime-binaries.json') for x in (a,b)]
        c['same_linked_libraries_and_frontend']=ba['linked_objects']==bc['linked_objects'] and ba['executables']['super_lio_node']==bc['executables']['super_lio_node'] and ba['executables']['rtk_hf_estimator']!=bc['executables']['rtk_hf_estimator']
        q['executables']=[x['executables'] for x in (ba,bc)]
        ra,rb=[read(x/'execution-receipt.json') for x in (a,b)]
        c['same_sensor_contract_and_exact_callbacks']=ra['contract_key']==rb['contract_key'] and read(a/'input-manifest.json')==read(b/'input-manifest.json') and all(r['exact_callbacks'] and r['association_pass'] and r['replay_pass'] and r['evaluation_pass'] for r in (ra,rb))
        qa,qb=[keyed(readcsv(x/'C00/gnss_quality.csv')) for x in (a,b)]
        q['gate']=agreement(qa,qb,('state','reason','accepted'))
        sig=[]
        for k in set(qa)&set(qb):
            if qa[k]['accepted']==qb[k]['accepted']=='1':
                for f in ('sigma_x','sigma_y','sigma_z'):
                    u,v=float(qa[k][f]),float(qb[k][f]);assert math.isfinite(u) and math.isfinite(v) and u>0 and v>0
                    sig.append(abs(u-v)/u)
        assert sig
        q['gate']['sigma_relative']=distribution(np.array(sig))
        c['gate_compatibility']=q['gate']['epoch_jaccard']>=lim['min_gate_epoch_jaccard'] and q['gate']['agreement']>=lim['min_decision_agreement'] and q['gate']['sigma_relative']['p95']<=lim['max_sigma_relative_p95']
        hold=[keyed(readcsv(x/'C00/hold_decisions.csv')) for x in (a,b)];q['hold']=agreement(*hold,('hold','force_keyframe_request'))
        c['hold_compatibility']=q['hold']['epoch_jaccard']>=lim['min_gate_epoch_jaccard'] and q['hold']['agreement']>=lim['min_decision_agreement']
        ev=[keyed(r for r in readcsv(x/'C00/events.csv') if r['event']=='gnss_submitted') for x in (a,b)];assert all(ev)
        q['submitted']={'counts':[len(v) for v in ev],'jaccard':jaccard(*ev)};c['submitted']=q['submitted']['jaccard']>=lim['min_submitted_epoch_jaccard']
        fa,fb=map(factor_trace,(a,b));common=sorted(set(fa[0])&set(fb[0]),key=lambda k:(k[1],k[0],k[2]));assert common
        bad=[k for k in common if fa[0][k][0]!=fb[0][k][0] or abs(fa[0][k][1]-fb[0][k][1])>1e-6]
        key=bad[0] if bad else None
        q['factor']={'counts':[fa[1],fb[1]],'strict_association_pass':[fa[2],fb[2]],'raw_association_count':[fa[3],fb[3]],'epoch_jaccard':jaccard(fa[0],fb[0]),'state_time_differences':len(bad),'first_state_time_difference':None if key is None else {'key':key,'legacy':fa[0][key],'candidate':fb[0][key]}}
        c['association']=fa[2] and fb[2] and q['factor']['epoch_jaccard']>=lim['min_submitted_epoch_jaccard']
        q['trajectory']={name:trajectory(a/'C00'/name,b/'C00'/name) for name in ('lio_local.tum','hf_local.tum','traj_online.txt')}
        c['trajectory_overlap']=all(x['overlap']>=lim['min_trajectory_overlap'] for x in q['trajectory'].values())
        g=q['trajectory']['traj_online.txt'];c['global_delta']=g['rms']<=lim['max_global_delta_rms_m'] and g['p95']<=lim['max_global_delta_p95_m'] and g['peak']<=lim['max_global_delta_peak_m']
        accuracy={}
        for arm in ('legacy','candidate'):
            r=read(root/'paired'/arm/dataset/'result.json');assert r['sequence']==cfg['sequence'] and r['runtime_rate']==1 and not r['map_enabled']
            m=r['metrics_by_height']['48.22']['all'] if dataset=='rtk-slam' else r['primary']
            n=cfg['expected_n'];checks=[{'arm':x['arm'],'metric':x['metric'],'baseline':x['baseline'],'value':m[x['arm']][x['metric']],'tolerance':x['tolerance'],'pass':abs(m[x['arm']][x['metric']]-x['baseline'])<=x['tolerance']} for x in cfg['historical_metrics']]
            accuracy[arm]={'metrics':m,'continuity':r['continuity'],'historical_checks':checks,'sample_pass':m['lio']['n']==m['hf']['n']==n}
            c[arm+'_historical_accuracy']=accuracy[arm]['sample_pass'] and all(x['pass'] for x in checks)
        q['accuracy']=accuracy
    except Exception as e:
        q['error']=f'{type(e).__name__}: {e}'
    q['pass']=bool(c) and all(c.values()) and 'error' not in q
    out.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(out.read_text())
    return 0 if q['pass'] else 2
if __name__=='__main__':sys.exit(main(sys.argv[1]))
