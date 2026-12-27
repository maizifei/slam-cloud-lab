#!/usr/bin/env python3
"""Building00 R2 zero-delay vs existing 80ms scheduler, diagnostic only.
No new estimator binary, no change to 25ms, no acceptance of altered profile.
"""
import importlib.util,json,sys,os,hashlib
from pathlib import Path
import yaml
HERE=Path(__file__).resolve().parent
ROOT=Path('evidence')
def read(p):return json.loads(Path(p).read_text())
def write(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def launcher():
    p=Path('runner-generated/replay_migration.py');s=p.read_text()
    old="aparams.update(gnss_gate_profile='i2nav_1hz_legacy',gnss_rate_hz=1.)"
    assert s.count(old)==1
    t=s.replace(old,old+"\naparams['factor_delay_s']=0.08 # isolated scheduling diagnostic only")
    assert 'I2NAV_REFERENCE_DIR' not in t and 'truth_mid360_enu_flu.tum' not in t
    compile(t,'p2e-building-delay-diagnostic','exec')
    q=p.with_name('replay_delay_diagnostic.py');q.write_text(t)
    write(ROOT/'building-diagnostic-launcher.json',dict(original_sha256=sha(p),diagnostic_sha256=sha(q),only_change='adapter.factor_delay_s=0.08 (LIO and GNSS scheduling); observation timestamps and 25ms unchanged',formal_admission=False,promotion=False))
def startup(p):
    rows=[];keys=[];updates=[];t0=None
    with (p/'hf.log').open(errors='replace') as h:
        for i,line in enumerate(h,1):
            if 'HF_C3_KEY,' in line and len(keys)<18:keys.append(dict(line=i,trace=line.strip()))
            if 'HF_C3_UPDATE,' in line and len(updates)<4:updates.append(dict(line=i,trace=line.strip()))
            if 'HF_E2BR_ASSOC,' in line and len(rows)<10:
                rows.append(dict(line=i,trace=line.strip()))
    return dict(first_associations=rows,first_keys=keys,first_updates=updates,scope='log order; optimizer keys reported at updates, not exact availability wall clock')
def audit():
    import input_receipt as inp
    import audit as base
    spec=importlib.util.spec_from_file_location('i2nav_association_audit',HERE.parent/'p2c2/report.py')
    a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)
    diag=ROOT/'building-delay-diagnostic';control=ROOT/'i2nav-b2';a.OUT=diag
    q=dict(stage='P2-E-A-R1 Building00 scheduling diagnostic',formal_admission=False,promotion=False,changed_only='factor_delay_s: 0.0 -> 0.08')
    q['prior_control']=read(ROOT/'p2c2-report.json')['association']
    q['control_startup']=startup(control);q['diagnostic_startup']=startup(diag)
    q['diagnostic_association']=a.audit_factors()
    q['diagnostic_callbacks']=a.exact_callbacks()
    q['diagnostic_summary']=read(diag/'adapter_summary.json');q['control_summary']=read(control/'adapter_summary.json')
    q['diagnostic_accuracy']=read(diag/'accuracy.json');q['control_accuracy']=read(control/'accuracy.json')
    q['diagnostic_native_gates']=read(diag/'gates.json')
    q['motion_compensated']=dict(control=base.continuity(control/'lio_local.tum',control/'traj_online.txt'),diagnostic=base.continuity(diag/'lio_local.tum',diag/'traj_online.txt'))
    # Prove only the scheduler parameter changed, not output path, covariance, or gate.
    def params(p):
        v=yaml.safe_load((p/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters'];a=v['adapter'];a.pop('output_dir');return v
    x,y=params(control),params(diag);d0=x['adapter'].pop('factor_delay_s',0.);d1=y['adapter'].pop('factor_delay_s',0.)
    assert d0==0. and d1==.08 and x==y
    q['config_only_delay_changed']=True
    q['runtime_identity']=base.runtime(ROOT/'building-diagnostic-runtime/runtime-binaries.json')
    q['immutable_input']=inp.verify(Path.cwd(),'building00','historical_cas',read(ROOT/'input-before.json'))
    q['all_callbacks_exact']=all(c['exact'] for c in q['diagnostic_callbacks'].values())
    q['strict_submitted_factor_association']=q['diagnostic_association']['association_pass']
    q['diagnostic_tail_pending']=q['diagnostic_summary']['lio_pending_at_shutdown']
    q['gate_scope']='strict submitted-factor association and accounting; changed delay explicitly excludes this arm from historical acceptance; pending tail reported without hiding loss'
    assert q['runtime_identity'] and q['immutable_input'] and q['all_callbacks_exact']
    write(ROOT/'building-diagnostic.json',q);print(json.dumps(q,indent=2))
if __name__=='__main__':
    {'launcher':launcher,'audit':audit}[sys.argv[1]]()
