#!/usr/bin/env python3
"""P2-C1 adapter comparison on the OLD i2Nav HF underlay; association migration not attempted."""
import csv,json,math,sqlite3,struct,sys
from pathlib import Path
import numpy as np,yaml
HERE=Path(__file__).resolve().parent
V2=HERE.parents[1]
sys.path.insert(0,str(V2/'p1'))
from compare import readcsv,keyed,jaccard,distribution,trajectory
sys.path.insert(0,str(V2/'p1/repeat'))
# Load existing frozen factor parser explicitly; this script is also called report.py.
import importlib.util
sp=importlib.util.spec_from_file_location('frozen_repeat_report',V2/'p1/repeat/report.py')
mod=importlib.util.module_from_spec(sp);sp.loader.exec_module(mod)
factor_compare=mod.factor_compare

def read(p):return json.loads(p.read_text())
def params(p):
    d=yaml.safe_load((p/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
    d['adapter'].pop('output_dir')
    return d
def compare_epochs(x,y,fields):
    common=sorted(set(x)&set(y));assert common
    diff=[k for k in common if any(x[k][f]!=y[k][f] for f in fields)]
    first=diff[0] if diff else None
    return dict(counts=[len(x),len(y)],jaccard=jaccard(x,y),agreement=1-len(diff)/len(common),different=len(diff),first=None if first is None else dict(unix_s=first/1000,legacy={f:x[first][f] for f in fields},candidate={f:y[first][f] for f in fields}))
def expected_gnss(view):
    # Header time (not bag delivery time), preserving exact integer ns.
    with sqlite3.connect((view/'sensors/bag.db3').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        (topic,typ)=db.execute("select id,type from topics where name=?",('/novatel/oem7/fix',)).fetchone()
        assert typ=='sensor_msgs/msg/NavSatFix'
        expected=[]
        for (raw,) in db.execute("select substr(data,1,12) from messages where topic_id=? order by timestamp,id",(topic,)):
            assert len(raw)==12 and raw[:2] in (b'\0\0',b'\0\1')
            sec,ns=struct.unpack_from('<iI' if raw[1] else '>iI',raw,4)
            assert 0<=ns<10**9 and sec>0
            expected.append(sec*10**9+ns)
    assert expected and all(x<y for x,y in zip(expected,expected[1:]))
    return expected
def main():
    root=Path('evidence');a=root/'i2nav-legacy';b=root/'i2nav-b2';cfg=read(HERE/'request.json')
    lim=cfg['compatibility_limits'];q=dict(stage='P2-C1',sequence=cfg['sequence'],association_migration=False,promotion=False,checks={})
    c=q['checks']
    try:
        pa,pb=params(a),params(b)
        c['explicit_profile']=pb['adapter'].pop('gnss_gate_profile')=='i2nav_1hz_legacy' and pb['adapter'].pop('gnss_rate_hz')==1.
        c['other_parameters_equal']=pa==pb
        c['legacy_scheduling']=pa['adapter']['recovery']==2 and pa['adapter']['max_dt']==.035 and pa['adapter'].get('factor_delay_s',0.)==0. and pa['adapter'].get('alignment_policy','baseline')=='baseline' and pa['adapter']['gnss_quality_mode']=='recovery'
        policy=read(b/'unified_policy_receipt.json');obs=read(b/'observation_policy_receipt.json')
        c['actual_policy']=policy==dict(profile='i2nav_1hz_legacy',rate_hz=1,continuity_s=1.6,hold_outage_s=.5,healthy_state_s=.1,healthy_report_s=.3,gate_gap_s=1.6,gate_step_s=1.6,recovery_samples=5,recovery_duration_s=3.9,factor_delay_s=0.)
        c['actual_observation_policy']=obs==dict(continuity_distance_m=8.,valid_status_and_covariance=True,strict_post_lock=False,transport='legacy_best_effort',factor_label='OEM7_position',alignment='baseline',precheck_fixes=2,init_max_dt_s=.035)
        q.update(policy=policy,observation_policy=obs)
        ba,bb=[read(x/'runtime-binaries.json') for x in (a,b)]
        c['same_old_hf_libraries_and_frontend']=ba['linked_objects']==bb['linked_objects'] and ba['executables']['super_lio_node']==bb['executables']['super_lio_node'] and ba['executables']['rtk_hf_estimator']!=bb['executables']['rtk_hf_estimator']
        q['executables']=[i['executables'] for i in (ba,bb)]
        ra,rb=[read(x/'execution-receipt.json') for x in (a,b)]
        c['same_input_valid_replays']=ra['contract_key']==rb['contract_key']==cfg['sequence'] and all(r['association_pass'] and r['replay_pass'] and r['evaluation_pass'] for r in (ra,rb)) and read(a/'cache-receipt.json')==read(b/'cache-receipt.json')
        sums=[read(x/'adapter_summary.json') for x in (a,b)];q['admission_counters']=sums
        # Old path has only monitor counts; do not silently claim exact internal callback equivalence.
        e=expected_gnss(Path('runner-input'));actual=[int(x) for x in (b/'gnss_received_ns.txt').read_text().splitlines()]
        c['candidate_receipt_consistent']=len(actual)==sums[1]['gnss_seen'] and set(actual)<=set(e) and all(x<y for x,y in zip(actual,actual[1:])) and len(actual)>=.98*len(e)
        q['callback_scope']=dict(expected=len(e),candidate_received=len(actual),candidate_exact=actual==e,legacy_internal_exact=None,legacy_monitor=read(a/'runtime.json')['monitor_received'])
        c['admission_count_accounted']=sums[1]['gnss_seen']==sum(sums[1][k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and sums[1]['gnss_queue_drop']==0
        q['unmatched_or_pending_admitted']=sums[1]['gnss_admitted']-sums[1]['gnss_matched']
        q['shutdown_pending']={k:sums[1][k] for k in ('gnss_pending_at_shutdown','lio_pending_at_shutdown')}
        c['no_hold']=not readcsv(b/'hold_decisions.csv')
        qa,qb=[keyed(readcsv(x/'gnss_quality.csv')) for x in (a,b)]
        q['gate']=compare_epochs(qa,qb,('accepted','reason','state'))
        sig=[abs(float(qa[k][f])-float(qb[k][f]))/float(qa[k][f]) for k in set(qa)&set(qb) if qa[k]['accepted']==qb[k]['accepted']=='1' for f in ('sigma_x','sigma_y','sigma_z')]
        assert sig and all(math.isfinite(x) for x in sig)
        q['gate']['sigma_relative']=distribution(np.asarray(sig))
        c['gate_compatibility']=q['gate']['jaccard']>=lim['min_gate_epoch_jaccard'] and q['gate']['agreement']>=lim['min_decision_agreement'] and q['gate']['sigma_relative']['p95']<=lim['max_sigma_relative_p95']
        events=[keyed(r for r in readcsv(x/'events.csv') if r['event']=='gnss_submitted') for x in (a,b)]
        assert all(events);q['submitted']=dict(counts=[len(x) for x in events],jaccard=jaccard(*events))
        c['submitted_compatibility']=q['submitted']['jaccard']>=lim['min_submitted_epoch_jaccard']
        q['association']=factor_compare(a,b,'i2nav-robot',min(set(qa)&set(qb))/1000.)
        f=q['association']
        c['association']=f['a_rejects']==f['b_rejects']==0 and f['a_max_abs_dt_s']<=.0250001 and f['b_max_abs_dt_s']<=.0250001 and f['actual_factor_epoch_jaccard']>=lim['min_submitted_epoch_jaccard']
        q['trajectory']={name:trajectory(a/name,b/name) for name in ('lio_local.tum','hf_local.tum','traj_online.txt')}
        c['trajectory_overlap']=all(x['overlap']>=lim['min_trajectory_overlap'] for x in q['trajectory'].values())
        g=q['trajectory']['traj_online.txt'];c['global_delta']=g['rms']<=lim['max_global_delta_rms_m'] and g['p95']<=lim['max_global_delta_p95_m'] and g['peak']<=lim['max_global_delta_peak_m']
        headings=[(x/'heading_alignment.txt').read_text().splitlines()[0].split() for x in (a,b)]
        q['heading_initialization']=[dict(timestamp=float(x[0]),yaw_rad=float(x[1]),fit_rmse_m=float(x[2]),span_m=float(x[3])) for x in headings]
        accuracy={}
        for arm,dir in [('legacy','c2-legacy'),('candidate','c2')]:
            r=read(root/dir/cfg['sequence']/'result.json');assert r['sequence']==cfg['sequence'] and r['runtime_rate']==1 and not r['map_enabled']
            m=r['primary'];n=cfg['expected_n']
            checks=[dict(arm=x['arm'],metric=x['metric'],baseline=x['baseline'],value=m[x['arm']][x['metric']],tolerance=x['tolerance'],passed=abs(m[x['arm']][x['metric']]-x['baseline'])<=x['tolerance']) for x in cfg['historical_metrics']]
            accuracy[arm]=dict(metrics=m,sample_pass=m['lio']['n']==m['hf']['n']==n,historical_checks=checks,continuity=r['continuity'],causal_hf_companion=r['causal_hf_companion'])
            c[arm+'_historical_accuracy']=accuracy[arm]['sample_pass'] and all(x['passed'] for x in checks)
        q['accuracy']=accuracy
    except Exception as e:
        q['error']=f'{type(e).__name__}: {e}'
    q['pass']=bool(c) and all(c.values()) and 'error' not in q
    out=root/'p2c1-report.json';out.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(out.read_text())
    return 0 if q['pass'] else 2
if __name__=='__main__':sys.exit(main())
