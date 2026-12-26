#!/usr/bin/env python3
"""Strict migration audit; never convert rejected or missing factors into a passed replay."""
import collections,csv,hashlib,json,math,os,sqlite3,struct,sys
from pathlib import Path
import yaml
HERE=Path(__file__).resolve().parent
ROOT=Path('evidence'); OUT=ROOT/'i2nav-b2'
SEQ=os.environ['SEQUENCE']; CFG=json.loads((HERE/'request.json').read_text()); CASE=CFG['cases'][SEQ]
LABELS={'LioAbsolute','OEM7_position'}
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def finite(x):
    v=float(x); return v if math.isfinite(v) else None
def near(a,b):
    if isinstance(a,dict) and isinstance(b,dict): return a.keys()==b.keys() and all(near(a[k],b[k]) for k in a)
    if isinstance(a,list) and isinstance(b,list): return len(a)==len(b) and all(near(x,y) for x,y in zip(a,b))
    if type(a)==float or type(b)==float:return isinstance(a,(int,float)) and isinstance(b,(int,float)) and math.isclose(a,b,abs_tol=1e-12,rel_tol=1e-12)
    return a==b
def expected(topic,typ):
    p=(Path('runner-input/sensors/bag.db3')).resolve()
    with sqlite3.connect(p.as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        (tid,t)=db.execute('select id,type from topics where name=?',(topic,)).fetchone();assert t==typ
        v=[]
        for (raw,) in db.execute('select substr(data,1,12) from messages where topic_id=? order by timestamp,id',(tid,)):
            assert len(raw)==12 and raw[:2] in (b'\0\0',b'\0\1')
            sec,ns=struct.unpack_from('<iI' if raw[1] else '>iI',raw,4)
            assert sec>0 and 0<=ns<10**9
            v.append(sec*10**9+ns)
    assert v and all(x<y for x,y in zip(v,v[1:])),topic
    return v
def exact_callbacks():
    q={}
    for name,topic,typ in [
        ('imu_received_ns.txt','/livox/mid360/imu','sensor_msgs/msg/Imu'),
        ('lio_imu_received_ns.txt','/livox/mid360/imu','sensor_msgs/msg/Imu'),
        ('lio_lidar_received_ns.txt','/livox/mid360/points','livox_ros_driver2/msg/CustomMsg'),
        ('gnss_received_ns.txt','/novatel/oem7/fix','sensor_msgs/msg/NavSatFix')]:
        exp=expected(topic,typ); p=OUT/name
        act=[int(x) for x in p.read_text().splitlines()] if p.exists() else []
        mismatch=next((i for i,(x,y) in enumerate(zip(exp,act)) if x!=y),None)
        q[name]=dict(expected=len(exp),actual=len(act),exact=exp==act,trace_present=p.exists(),first_mismatch_index=mismatch if mismatch is not None else (min(len(exp),len(act)) if len(exp)!=len(act) else None),expected_sha256=hashlib.sha256((''.join(str(x)+'\n' for x in exp)).encode()).hexdigest(),actual_sha256=sha(p) if p.exists() else None)
    return q
def audit_factors():
    raw=[];diag=[]
    for line in (OUT/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            a=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            if a[0] not in LABELS:continue
            assert len(a)==6,a
            name,t,key,dt,g,ok=a;raw.append((name,float(t),finite(key),finite(dt),float(g),int(ok)))
        elif 'HF_DIAG_FACTOR,' in line:
            a=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            if a[0] not in LABELS:continue
            assert len(a)==5,a
            name,t,status,key,dt=a;assert status in ('buffered','association_rejected','buffer_rejected')
            diag.append((name,float(t),status,finite(key),finite(dt)))
    def key(x):return (x[0],round(x[1]*1e6))
    raw_epochs=collections.Counter(key(x) for x in raw);diag_epochs=collections.Counter(key(x) for x in diag)
    badraw=[x for x in raw if x[5]!=1 or x[2] is None or x[3] is None or abs(x[3])>.025000001 or x[4]!=.025]
    baddiag=[x for x in diag if x[2]!='buffered' or x[3] is None or x[4] is None or abs(x[4])>.025000001]
    counts=dict(collections.Counter(x[0]+':'+x[2] for x in diag));rawcounts=dict(collections.Counter(x[0] for x in raw))
    # The same selected graph timestamp and delta must appear in raw acceptance and actual-buffer logs.
    matches=collections.Counter((key(x),round(x[2]*1e6),round(x[3]*1e6)) for x in raw if x[5]==1 and x[2] is not None and x[3] is not None)
    actual=collections.Counter((key(x),round(x[3]*1e6),round(x[4]*1e6)) for x in diag if x[2]=='buffered' and x[3] is not None and x[4] is not None)
    summary=read(OUT/'adapter_summary.json')
    expected_counts={'LioAbsolute:buffered':summary['lio_submitted'],'OEM7_position:buffered':summary['gnss_submitted']}
    q=dict(raw_counts=rawcounts,counts=counts,submitted_counts=expected_counts,raw_rejected_or_outside=len(badraw),buffer_rejected_or_outside=len(baddiag),first_bad_raw=badraw[:10],first_bad_buffer=baddiag[:10],raw_actual_epoch_multiset_equal=raw_epochs==diag_epochs,accepted_actual_state_multiset_equal=matches==actual,missing_raw_epochs=sum((diag_epochs-raw_epochs).values()),missing_buffer_epochs=sum((raw_epochs-diag_epochs).values()),max_abs_buffered_dt_s=max((abs(x[4]) for x in diag if x[2]=='buffered' and x[4] is not None),default=None),max_abs_by_label={k:max((abs(x[4]) for x in diag if x[0]==k and x[2]=='buffered' and x[4] is not None),default=None) for k in sorted(LABELS)})
    q['association_pass']=set(rawcounts)==LABELS and set(counts)==set(expected_counts) and all(expected_counts.values()) and counts==expected_counts and not badraw and not baddiag and matches==actual and raw_epochs==diag_epochs
    return q
def audit():
    q=dict(stage=CFG['stage'],sequence=SEQ,checks={},promotion=False,migration=CFG['migration']); c=q['checks']; errors={}
    def gate(name,fn):
        try:c[name]=bool(fn())
        except Exception as e:c[name]=False;errors[name]=f'{type(e).__name__}: {e}'
    def factors():
        q['association']=audit_factors();return q['association']['association_pass']
    def callbacks():
        q['callback_receipts']=exact_callbacks();return all(x['exact'] for x in q['callback_receipts'].values())
    def config():
        params=yaml.safe_load((OUT/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters'];params['adapter'].pop('output_dir')
        q['policy']=read(OUT/'unified_policy_receipt.json');q['observation_policy']=read(OUT/'observation_policy_receipt.json')
        graph=yaml.safe_load((OUT/'hf_core.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
        q['graph']=dict(imu_rate=graph['sensor_params']['imuRate'],stride=graph['sensor_params']['createStateEveryNthImuMeasurement'],qr=not graph['graph_params']['realTimeSmootherUseCholeskyFactorization'])
        return near(params,CASE['historical_adapter_params']) and sha(OUT/'hf_core.yaml')==CFG['hf_core_sha256'] and q['graph']==dict(imu_rate=200,stride=5,qr=True) and q['policy']['profile']=='i2nav_1hz_legacy' and q['policy']['factor_delay_s']==0. and q['observation_policy']['factor_label']=='OEM7_position' and q['observation_policy']['alignment']=='baseline' and q['observation_policy']['valid_status_and_covariance'] and not q['observation_policy']['strict_post_lock'] and not read(OUT/'contract_used.json')['fixed_status_claim']
    def counts():
        s=read(OUT/'adapter_summary.json');old=CASE['historical_summary'];q['summary']=s;q['historical_summary']=old
        q['submitted_count_difference']={k:s[k]-old[k] for k in ('lio_received','lio_submitted','gnss_submitted','gnss_seen')}
        return s['lio_received']>=old['lio_received'] and s['lio_submitted']>=old['lio_submitted'] and s['gnss_seen']==old['gnss_seen'] and s['gnss_seen']==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and s['gnss_queue_drop']==s['gnss_pending_at_shutdown']==s['lio_pending_at_shutdown']==s['gnss_nonmonotonic']==0 and s['gnss_admitted']==s['gnss_matched'] and s['gnss_submitted']>=.98*old['gnss_submitted']
    def runtime_gate():
        r=read(OUT/'runtime.json');q['runtime']=r;q['native_gates']=read(OUT/'gates.json')
        return r['rate']==1 and r['variant']=='recovery' and all(q['native_gates'].values()) and not (ROOT/'evaluator-failed.txt').exists()
    def identity():
        a=read(OUT/'runtime-binaries.json');b=read(ROOT/'candidate-after-replay/runtime-binaries.json');q['executables']=a['executables']
        return a==b==read(ROOT/'candidate-build/runtime-binaries.json')
    gate('config_preserved',config);gate('actual_strict_association',factors);gate('all_callbacks_exact',callbacks);gate('no_lio_submission_loss_and_admission_accounted',counts)
    gate('runtime_and_native_evaluator',runtime_gate);gate('no_hold',lambda:not list(csv.DictReader((OUT/'hold_decisions.csv').open())))
    gate('runtime_identity',identity);gate('verified_sensor_payload',lambda:read(OUT/'cache-receipt.json')['verified_payload'] and read(OUT/'cache-receipt.json')['reference_excluded'])
    q['errors']=errors
    q['pre_accuracy_pass']=all(c.values())
    if (OUT/'accuracy.json').exists():q['diagnostic_accuracy']=read(OUT/'accuracy.json')
    if (OUT/'trajectory_stats.json').exists():q['trajectory_stats']=read(OUT/'trajectory_stats.json')
    if (OUT/'heading_alignment.txt').exists():q['heading_initialization']=(OUT/'heading_alignment.txt').read_text().splitlines()[0]
    write(ROOT/'p2c2-audit.json',q)
    print(json.dumps(q,indent=2,allow_nan=False))
def finish():
    q=read(ROOT/'p2c2-audit.json');c=q['checks'];p=ROOT/'c2'/SEQ/'result.json'
    c['paired_metrics_available']=p.is_file() and not (ROOT/'score-failed.txt').exists()
    if p.is_file():
        r=read(p);m=r['primary'];n=CASE['expected_n']
        q['paired_accuracy']=m;q['causal_hf_companion']=r['causal_hf_companion'];q['continuity']=r['continuity'];q['translation_displacement_rpe']=r['translation_displacement_rpe']
        q['historical_accuracy']=[dict(**x,value=m[x['arm']][x['metric']],pass_metric=abs(m[x['arm']][x['metric']]-x['baseline'])<=x['tolerance']) for x in CASE['historical_metrics']]
        c['exact_historical_sample_count']=m['lio']['n']==m['hf']['n']==n
        c['historical_rmse']=all(x['pass_metric'] for x in q['historical_accuracy'])
    else:c['exact_historical_sample_count']=c['historical_rmse']=False
    q['pass']=all(c.values());q['known_previous_association_excess_ms']=CASE['known_previous_association_excess_ms']
    write(ROOT/'p2c2-report.json',q)
    print(json.dumps(q,indent=2,allow_nan=False))
    return 0 if q['pass'] else 2
if __name__=='__main__':
    if sys.argv[1]=='audit':audit()
    else:sys.exit(finish())
