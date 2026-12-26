#!/usr/bin/env python3
"""Cross-run common-backend regression against the exact qualified prior unified arms.
No raw trajectory alignment, no candidate compilation, no changed algorithm parameters.
"""
import collections, hashlib, json, math, os, sys
from pathlib import Path
import numpy as np
import yaml
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'p1'))
from compare import readcsv,keyed,jaccard,distribution,trajectory
ROOT=Path('evidence'); OLD=Path('historical/evidence/native'); NEW=ROOT/'native'
REQ=json.loads((HERE/'request.json').read_text())
LABELS={'LioAbsolute','GNSS_fixed'}
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def write(p,q):p.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
def cfg(dataset):return REQ['cases'][dataset]
def params(p):
    v=yaml.safe_load((p/'C00/adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
    v['adapter'].pop('output_dir')
    return v
def checked_baseline(dataset):
    c=cfg(dataset)
    for rel,d in c['baseline_files'].items():
        assert sha(OLD/rel)==d,rel
    r=read(OLD/'execution-receipt.json')
    assert (r['dataset'],r['sequence'])==(dataset,c['sequence'])
    assert all(r[k] for k in ('exact_callbacks','association_pass','replay_pass','evaluation_pass'))
    p=read(OLD/'runtime-binaries.json'); assert p['executables']==c['previous_executables']
    return True
def input_identity():
    assert read(OLD/'input-manifest.json')==read(NEW/'input-manifest.json'),'exact historical payload manifest'
    assert read(OLD/'expected_receipt_manifest.json')==read(NEW/'expected_receipt_manifest.json'),'header stamp identity'
    for k in ('experiment.yaml','super_lio.yaml','hf_core.yaml'):
        assert sha(OLD/k)==sha(NEW/k),'frozen config '+k
    c=read(NEW/'cache-receipt.json')
    assert c['verified_payload'] and c['reference_excluded']
    return True
def agreement(a,b,fields):
    common=sorted(set(a)&set(b));assert common,'no common events'
    bad=[k for k in common if any(a[k][f]!=b[k][f] for f in fields)]
    first=bad[0] if bad else None
    return dict(counts=[len(a),len(b)],epoch_jaccard=jaccard(a,b),agreement=1-len(bad)/len(common),different=len(bad),first_difference=None if first is None else {'unix_s':first/1000,'prior':{f:a[first][f] for f in fields},'candidate':{f:b[first][f] for f in fields}})
def factors(p):
    raw=collections.Counter(); actual=collections.Counter(); epochs=collections.Counter()
    raw_n=collections.Counter(); diag_n=collections.Counter(); errors=[]; maxdt={}
    for line in (p/'C00/hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            name,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            t=float(t); k=float(k);dt=float(dt);raw_n[name]+=1
            if name not in LABELS or not (math.isfinite(k) and math.isfinite(dt) and abs(dt)<=.025000001 and float(g)==.025 and int(ok)==1):
                errors.append(('raw',name,t,str(k),str(dt),ok));continue
            raw[(name,round(t*1e6),round(k*1e6),round(dt*1e6))]+=1
        elif 'HF_DIAG_FACTOR,' in line:
            name,t,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            t=float(t);k=float(k);dt=float(dt);diag_n[name+':'+status]+=1
            if name not in LABELS or status!='buffered' or not (math.isfinite(k) and math.isfinite(dt) and abs(dt)<=.025000001):
                errors.append(('buffer',name,t,status,str(k),str(dt)));continue
            actual[(name,round(t*1e6),round(k*1e6),round(dt*1e6))]+=1
            epochs[(name,round(t*1e6))]+=1
            maxdt[name]=max(abs(dt),maxdt.get(name,0))
    s=read(p/'C00/adapter_summary.json');n={'LioAbsolute':s['lio_submitted'],'GNSS_fixed':s['gnss_submitted']}
    passed=all(n.values()) and raw_n==n and diag_n=={k+':buffered':v for k,v in n.items()} and not errors and raw==actual
    q=dict(pass_strict=passed,raw_counts=dict(raw_n),buffer_counts=dict(diag_n),raw_buffer_state_multiset_equal=raw==actual,raw_buffer_missing=sum((raw-actual).values()),buffer_raw_missing=sum((actual-raw).values()),max_abs_s=maxdt,invalid_count=len(errors),first_invalid=errors[:10])
    return q,epochs,actual
def compare_traces(a,b):
    lim=REQ['compatibility_limits'];res={};c={}
    qa,qb=[keyed(readcsv(x/'C00/gnss_quality.csv')) for x in (a,b)]
    res['gate']=agreement(qa,qb,('state','reason','accepted'))
    sig=[]
    for k in set(qa)&set(qb):
        if qa[k]['accepted']==qb[k]['accepted']=='1':
            for f in ('sigma_x','sigma_y','sigma_z'):
                u,v=float(qa[k][f]),float(qb[k][f]);assert math.isfinite(u) and math.isfinite(v) and u>0 and v>0
                sig.append(abs(u-v)/u)
    assert sig
    res['gate']['sigma_relative']=distribution(np.array(sig))
    c['gate_compatibility']=res['gate']['epoch_jaccard']>=lim['min_gate_epoch_jaccard'] and res['gate']['agreement']>=lim['min_decision_agreement'] and res['gate']['sigma_relative']['p95']<=lim['max_sigma_relative_p95']
    hold=[keyed(readcsv(x/'C00/hold_decisions.csv')) for x in (a,b)]
    res['hold']=agreement(*hold,('hold','force_keyframe_request'))
    c['hold_compatibility']=res['hold']['epoch_jaccard']>=lim['min_gate_epoch_jaccard'] and res['hold']['agreement']>=lim['min_decision_agreement']
    ev=[keyed(r for r in readcsv(x/'C00/events.csv') if r['event']=='gnss_submitted') for x in (a,b)]
    assert all(ev);res['submitted']=dict(counts=[len(x) for x in ev],jaccard=jaccard(*ev))
    c['submitted_epoch_compatibility']=res['submitted']['jaccard']>=lim['min_submitted_epoch_jaccard']
    fa,fb=map(factors,(a,b));union=fa[1]|fb[1];inter=fa[1]&fb[1]
    overlap=sum(inter.values())/max(1,sum(union.values()))
    res['factor']=dict(prior=fa[0],candidate=fb[0],epoch_multiset_jaccard=overlap,selected_state_multiset_overlap=sum((fa[2]&fb[2]).values())/max(1,sum((fa[2]|fb[2]).values())))
    c['strict_association_and_epoch_compatibility']=fa[0]['pass_strict'] and fb[0]['pass_strict'] and overlap>=lim['min_submitted_epoch_jaccard']
    res['trajectory']={name:trajectory(a/'C00'/name,b/'C00'/name) for name in ('lio_local.tum','hf_local.tum','traj_online.txt')}
    c['trajectory_overlap']=all(x['overlap']>=lim['min_trajectory_overlap'] for x in res['trajectory'].values())
    g=res['trajectory']['traj_online.txt']
    c['global_delta']=g['rms']<=lim['max_global_delta_rms_m'] and g['p95']<=lim['max_global_delta_p95_m'] and g['peak']<=lim['max_global_delta_peak_m']
    return res,c
def audit(dataset):
    case=cfg(dataset);q=dict(stage='P2-C2-B',dataset=dataset,sequence=case['sequence'],repeat=os.environ.get('REPEAT','1'),comparison='cross-run prior unified B1/B2 vs exact C2-A common runtime; not same-runner causal isolation',checks={},errors={},promotion=False)
    c=q['checks']
    def gate(name,fn):
        try:c[name]=bool(fn())
        except Exception as e:c[name]=False;q['errors'][name]=f'{type(e).__name__}: {e}'
    gate('historical_artifact_and_native_receipt',lambda:checked_baseline(dataset))
    gate('identical_sensor_payload_config_and_header_tapes',input_identity)
    def identity():
        now=read(NEW/'runtime-binaries.json');old=read(OLD/'runtime-binaries.json');r=read(ROOT/'candidate-build/runtime-binaries.json');after=read(ROOT/'runtime-after-replay/runtime-binaries.json')
        q['executables']=now['executables']
        changed=sorted(k for k in old['linked_objects'] if old['linked_objects'][k]!=now['linked_objects'].get(k))
        q['changed_linked_objects_vs_prior']=changed
        return now==r==after and now['executables']==REQ['common_runtime']['executables'] and len(now['linked_objects'])==REQ['common_runtime']['linked_objects'] and old['executables']['super_lio_node']==now['executables']['super_lio_node'] and old['linked_objects'].keys()==now['linked_objects'].keys() and changed==['libholistic_fusion.so'] and now['linked_objects']['libholistic_fusion.so']['sha256']==REQ['common_runtime']['hf_sha256']
    gate('exact_common_binary_and_libraries',identity)
    def profile():
        a,b=params(OLD),params(NEW);q['policy']=read(NEW/'C00/unified_policy_receipt.json');q['observation_policy']=read(NEW/'C00/observation_policy_receipt.json')
        return a==b and q['policy']==read(OLD/'C00/unified_policy_receipt.json') and q['observation_policy']==dict(continuity_distance_m=2.,valid_status_and_covariance=False,strict_post_lock=False,transport='reliable_receipt',factor_label='GNSS_fixed',alignment='hold',precheck_fixes=3,init_max_dt_s=.02)
    gate('original_profile_and_all_parameters_preserved',profile)
    def receipt():
        r=read(NEW/'execution-receipt.json');a=read(NEW/'association_audit.json');d=read(NEW/'sensor_delivery_audit.json')
        q['native_association']=a;q['exact_callbacks']=d['variants']['C00']
        return r['dataset']==dataset and r['sequence']==case['sequence'] and all(r[k] for k in ('replay_pass','evaluation_pass','exact_callbacks','association_pass','heading_locked')) and all(v['pass_exact'] for v in d['variants']['C00'].values()) and a['state_every_n']==4 and a['delay_s']==.08 and not a['rejected'] and not a['buffered_outside_25ms']
    gate('native_execution_callbacks_and_original_state_schedule',receipt)
    def count():
        s=read(NEW/'C00/adapter_summary.json');a=read(OLD/'C00/adapter_summary.json');q['summary']=s;q['prior_summary']=a
        q['unmatched_admitted_after_pending_and_drop']=s['gnss_admitted']-s['gnss_matched']-s['gnss_pending_at_shutdown']-s['gnss_queue_drop']
        return s['lio_received']==a['lio_received'] and s['lio_submitted']==a['lio_submitted'] and s['gnss_submitted']>=.98*a['gnss_submitted'] and s['gnss_seen']==read(NEW/'expected_receipt_manifest.json')['gnss']['count']==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and s['gnss_queue_drop']==s['gnss_nonmonotonic']==s['strict_rejected']==0 and q['unmatched_admitted_after_pending_and_drop']>=0
    gate('no_lio_loss_known_gnss_accounting',count)
    try:
        results,checks=compare_traces(OLD,NEW);q.update(results);c.update(checks)
    except Exception as e:
        c['compatibility_trace_comparison']=False;q['errors']['compatibility_trace_comparison']=f'{type(e).__name__}: {e}'
    def accuracy():
        r=read(ROOT/'paired/candidate'/dataset/'result.json');assert r['sequence']==case['sequence'] and r['runtime_rate']==1 and not r['map_enabled']
        m=r['metrics_by_height']['48.22']['all'] if dataset=='rtk-slam' else r['primary']
        q['accuracy']=m;q['continuity']=r['continuity'];q['historical_checks']=[dict(**{k:x[k] for k in ('arm','metric','baseline','tolerance')},value=m[x['arm']][x['metric']],pass_metric=abs(m[x['arm']][x['metric']]-x['baseline'])<=x['tolerance']) for x in case['historical_metrics']]
        c['exact_historical_sample_count']=m['lio']['n']==m['hf']['n']==case['expected_n']
        return all(x['pass_metric'] for x in q['historical_checks'])
    gate('historical_accuracy',accuracy)
    q['pass']=all(c.values());write(ROOT/'p2c2b-report.json',q);print(json.dumps(q,indent=2,allow_nan=False));return 0 if q['pass'] else 2
def main():
    mode,dataset=sys.argv[1:3]
    if mode=='baseline':
        checked_baseline(dataset); print('Historical native artifact SHA-256 and receipts PASS')
    elif mode=='input':
        checked_baseline(dataset);input_identity(); print('Exact historical input manifest, normalized payload, header tapes and configs PASS')
    elif mode=='audit':sys.exit(audit(dataset))
    else:raise ValueError(mode)
if __name__=='__main__':main()
