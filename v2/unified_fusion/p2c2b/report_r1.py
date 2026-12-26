#!/usr/bin/env python3
"""Strict same-run RTK A/B replacing a failed historical *physical DB* identity gate.
Do not claim historical CDR equality without the historical DB. Both arms retain
the original compatibility gates (including diagnostics against archived B1).
"""
import collections, hashlib, json, math, os, sqlite3, struct, sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
import report as prior
ROOT=Path('evidence')
H=Path('historical/evidence/native')
HD=H.parent/'legacy/data-evidence'
N=ROOT/'native'
A=ROOT/'control'
VIEW=Path('runner-input')
DB='sensors/converted_0.db3'
LOCK=json.loads((HERE/'r1-lock.json').read_text())
REQ=prior.REQ
def read(p):return json.loads(p.read_text())
def sha(p):return prior.sha(p)
def write(p,q):prior.write(p,q)
def manifest_except_db(a,b):
    x=dict(a);y=dict(b);x['files']=dict(x['files']);y['files']=dict(y['files'])
    dx=x['files'].pop(DB);dy=y['files'].pop(DB)
    assert x==y,'source/reference/normalization contract differs outside physical DB hash'
    return dx,dy

def history_admission(dataset):
    assert dataset=='rtk-slam'
    prior.checked_baseline(dataset)
    for f,h in LOCK['historical_data_evidence_files'].items():assert sha(HD/f)==h,f
    old=read(H/'input-manifest.json');new=read(N/'input-manifest.json')
    dx,dy=manifest_except_db(old,new)
    oldb=read(HD/'bundle-manifest.json');newb=read(N/'data-evidence/bundle-manifest.json')
    assert manifest_except_db(oldb,newb)==(dx,dy),'bundle/input hash mismatch'
    for f in ('source-receipt.json','calibration.json','conversion.json','comparison.json'):
        assert sha(HD/f)==sha(N/'data-evidence'/f),'historical cold data evidence '+f
    for f in ('experiment.yaml','super_lio.yaml','hf_core.yaml'):
        assert sha(H/f)==sha(N/f),'frozen config '+f
    assert read(H/'expected_receipt_manifest.json')==read(N/'expected_receipt_manifest.json'),'header tapes changed'
    cache=read(N/'cache-receipt.json')
    assert cache['verified_payload'] and cache['reference_excluded']
    assert read(VIEW/'input-manifest.json')==new
    store=Path('runner-store')/new['contract_key']
    assert sha(store/'bundle-manifest.json')==cache['manifest_sha256']
    for f,v in newb['files'].items():
        if f==DB:continue
        assert sha(store/f)==v,'locked live data member '+f
    # The historical DB blob is not archived. No assertion of historical CDR equality.
    identified=dict(historical_db_sha256=dx,current_db_sha256=dy,historical_physical_db_equal=dx==dy,historical_serialized_message_equality_proven=False,all_other_bundle_members_and_contract_equal=True,
                    exact_header_tapes=True,source_reference_config_equal=True,
                    historical_manifest_sha256=sha(HD/'bundle-manifest.json'),current_manifest_sha256=sha(store/'bundle-manifest.json'),same_run_input_required=True)
    write(ROOT/'rtk-input-admission.json',identified)
    print(json.dumps(identified,indent=2))
    return identified

def canonical_fingerprint():
    """Canonical CDR tape hash: ignore DB pages, row IDs and topic IDs. Include topic
    name/type/serialization, record time, raw CDR length and bytes; stable tie order.
    This is evidence for future cold reruns, not proof about the absent historical DB.
    """
    m=read(VIEW/'input-manifest.json');p=VIEW/DB
    assert sha(p)==m['files'][DB]
    def field(h,b):
        h.update(struct.pack('>Q',len(b)));h.update(b)
    def digest_init():
        h=hashlib.sha256();field(h,b'rosbag2-sqlite-cdr-tape-v1');return h
    total=digest_init();cnt=collections.Counter()
    with sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        topics={}
        for i,name,typ,fmt in db.execute('SELECT id,name,type,serialization_format FROM topics ORDER BY name'):
            assert name not in [x[0] for x in topics.values()] and fmt=='cdr'
            topics[i]=(name,typ,fmt)
        hs={i:digest_init() for i in topics}
        inventory=m['topic_inventory']
        assert set(name for name,_,_ in topics.values())==set(inventory)
        for i,t,d in db.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id'):
            name,typ,fmt=topics[i]
            header=json.dumps([name,typ,fmt,t],ensure_ascii=False,separators=(',',':')).encode('utf-8')
            for h in (total,hs[i]):
                field(h,header);field(h,d)
            cnt[i]+=1
        assert all(cnt[i]==inventory[topics[i][0]]['count'] for i in topics)
    q=dict(schema='rosbag2-sqlite-cdr-tape-v1',physical_sha256=m['files'][DB],ordered_cdr_sha256=total.hexdigest(),topics={topics[i][0]:dict(type=topics[i][1],count=cnt[i],cdr_sha256=hs[i].hexdigest()) for i in topics},historical_cdr_sha256=None,historical_equality_proven=False)
    write(ROOT/'canonical-cdr-receipt.json',q)
    print(json.dumps(q,indent=2))
    return q

def audit(dataset):
    assert dataset=='rtk-slam'
    case=REQ['cases'][dataset]
    q=dict(stage='P2-C2-B-R1',comparison='same-run exact old B1 archive vs C2 common archive; one immutable normalized DB',dataset=dataset,sequence=case['sequence'],promotion=False,checks={},errors={})
    c=q['checks']
    def gate(name,fn):
        try:c[name]=bool(fn())
        except Exception as e:c[name]=False;q['errors'][name]=f'{type(e).__name__}: {e}'
    def input_identity():
        admission=read(ROOT/'rtk-input-admission.json');canonical=read(ROOT/'canonical-cdr-receipt.json')
        a,b=read(A/'input-manifest.json'),read(N/'input-manifest.json')
        assert a==b==read(VIEW/'input-manifest.json') and a['files'][DB]==admission['current_db_sha256']==canonical['physical_sha256']
        assert read(A/'expected_receipt_manifest.json')==read(N/'expected_receipt_manifest.json')==read(H/'expected_receipt_manifest.json')
        assert all(read(x/'cache-receipt.json')['verified_payload'] and read(x/'cache-receipt.json')['reference_excluded'] for x in (A,N))
        # Independently verify the exact consumer files once more after both runs.
        for path,digest in b['files'].items():assert sha(VIEW/path)==digest,path
        assert read(ROOT/'after-control-input.json')['db_sha256']==read(ROOT/'after-candidate-input.json')['db_sha256']==b['files'][DB]
        q['input_admission']=admission;q['canonical_cdr']=canonical
        return admission['all_other_bundle_members_and_contract_equal'] and admission['exact_header_tapes'] and admission['source_reference_config_equal']
    gate('same_run_exact_input_and_locked_historical_non_db_contract',input_identity)
    def runtime():
        old=read(A/'runtime-binaries.json');new=read(N/'runtime-binaries.json')
        assert old==read(ROOT/'control-build/runtime-binaries.json')==read(ROOT/'control-after-replay/runtime-binaries.json')==read(H/'runtime-binaries.json')
        assert new==read(ROOT/'candidate-build/runtime-binaries.json')==read(ROOT/'runtime-recheck/runtime-binaries.json')==read(ROOT/'runtime-after-replay/runtime-binaries.json')
        assert old['linked_objects'].keys()==new['linked_objects'].keys()
        changed=sorted(k for k in old['linked_objects'] if old['linked_objects'][k]!=new['linked_objects'][k])
        q['executables']={'old':old['executables'],'new':new['executables']};q['changed_linked_objects']=changed
        return old['executables']==case['previous_executables'] and new['executables']==REQ['common_runtime']['executables'] and len(new['linked_objects'])==REQ['common_runtime']['linked_objects'] and changed==['libholistic_fusion.so'] and new['linked_objects']['libholistic_fusion.so']['sha256']==REQ['common_runtime']['hf_sha256']
    gate('exact_b1_and_common_archived_runtime_identities',runtime)
    def profiles():
        a,b,h=[prior.params(x) for x in (A,N,H)]
        p=[read(x/'C00/unified_policy_receipt.json') for x in (A,N,H)]
        obs=read(N/'C00/observation_policy_receipt.json');q['policy']=p[1];q['observation_policy']=obs
        return a==b==h and p[0]==p[1]==p[2] and obs==dict(continuity_distance_m=2.,valid_status_and_covariance=False,strict_post_lock=False,transport='reliable_receipt',factor_label='GNSS_fixed',alignment='hold',precheck_fixes=3,init_max_dt_s=.02)
    gate('original_profiles_and_all_parameters_identical',profiles)
    def native(x):
        r=read(x/'execution-receipt.json');a=read(x/'association_audit.json');d=read(x/'sensor_delivery_audit.json')
        return r['dataset']==dataset and r['sequence']==case['sequence'] and all(r[k] for k in ('replay_pass','evaluation_pass','exact_callbacks','association_pass','heading_locked')) and all(v['pass_exact'] for v in d['variants']['C00'].values()) and a['state_every_n']==4 and a['delay_s']==.08 and not a['rejected'] and not a['buffered_outside_25ms']
    gate('control_native_callbacks_and_original_schedule',lambda:native(A))
    gate('candidate_native_callbacks_and_original_schedule',lambda:native(N))
    def counts():
        a,b,h=[read(x/'C00/adapter_summary.json') for x in (A,N,H)]
        q['control_summary']=a;q['candidate_summary']=b;q['historical_summary']=h
        q['unmatched_admitted_after_pending_and_drop']=b['gnss_admitted']-b['gnss_matched']-b['gnss_pending_at_shutdown']-b['gnss_queue_drop']
        return all(a[k]==b[k]==h[k] for k in ('lio_received','lio_submitted')) and b['gnss_submitted']>=.98*a['gnss_submitted'] and b['gnss_seen']==read(N/'expected_receipt_manifest.json')['gnss']['count']==sum(b[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and b['gnss_queue_drop']==b['gnss_nonmonotonic']==b['strict_rejected']==0 and q['unmatched_admitted_after_pending_and_drop']>=0
    gate('no_lio_loss_and_accounted_gnss',counts)
    # Do not relax any of the previously qualified algorithm thresholds.
    # Historical cross-run comparisons remain diagnostic as the historical DB differs,
    # but both also must meet the same numerical gates to admit this substage.
    for name,a,b in [('same_run',A,N),('historical_vs_control',H,A),('historical_vs_candidate',H,N)]:
        try:
            d,ch=prior.compare_traces(a,b);q[name]=d;c.update({name+'_'+k:v for k,v in ch.items()})
        except Exception as e:c[name+'_trace_comparison']=False;q['errors'][name]=f'{type(e).__name__}: {e}'
    def accuracy(tag):
        r=read(ROOT/'paired'/tag/dataset/'result.json')
        assert r['sequence']==case['sequence'] and r['runtime_rate']==1 and not r['map_enabled']
        m=r['metrics_by_height']['48.22']['all']
        rows=[dict(**{k:x[k] for k in ('arm','metric','baseline','tolerance')},value=m[x['arm']][x['metric']],pass_metric=abs(m[x['arm']][x['metric']]-x['baseline'])<=x['tolerance']) for x in case['historical_metrics']]
        q[tag+'_accuracy']=m;q[tag+'_continuity']=r['continuity'];q[tag+'_historical_checks']=rows
        c[tag+'_exact_historical_sample_count']=m['lio']['n']==m['hf']['n']==case['expected_n']
        return all(x['pass_metric'] for x in rows)
    for tag in ('control','candidate'):gate(tag+'_historical_accuracy',lambda tag=tag:accuracy(tag))
    q['pass']=all(c.values());write(ROOT/'p2c2b-r1-report.json',q);print(json.dumps(q,indent=2,allow_nan=False));return 0 if q['pass'] else 2

def main():
    mode=sys.argv[1]
    if mode=='input':
        history_admission('rtk-slam');canonical_fingerprint()
    elif mode in ('after-control','after-candidate'):
        m=read(VIEW/'input-manifest.json');d=sha(VIEW/DB)
        assert d==m['files'][DB]==read(ROOT/'canonical-cdr-receipt.json')['physical_sha256']
        write(ROOT/(mode+'-input.json'),dict(db_sha256=d,verified=True))
    elif mode=='audit':sys.exit(audit('rtk-slam'))
    else:raise ValueError(mode)
if __name__=='__main__':main()
