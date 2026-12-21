"""B2 native input consumer, recovery-only qualification. No provider invocation.
Use the same publish/restore/check_input primitives as native C00.
The frozen transport/estimator and evaluator are separated at the shutdown boundary.
"""
import argparse
import ast
import collections
import hashlib
import json
import math
import os
import re
from pathlib import Path
import sys
from native import case,read,write,require,digest,verify,publish,restore,check_input
HERE=Path(__file__).resolve().parent
FROZEN='b2e3378c238f8ba184e7be587a6ad7fe7a1e216f'
SCRIPT_SHA='48b4902e602f6e612a9d37e5d967d904c06187b421926eb71a2822d9669548fc'
EXPERIMENTS={'V2-P1-06-B2','V2-P1-06-B2-R'}
PAYLOAD_KEYS={'calibration.json','conversion.json','reference/truth_adis_ned_unix.tum',
              'reference/truth_mid360_enu_flu.tum','sensors/bag.db3','sensors/metadata.yaml'}

def validate_payload_lock(payload):
    require(isinstance(payload,dict) and set(payload)==PAYLOAD_KEYS,'historical payload paths mismatch')
    for path,sha in payload.items():
        require(isinstance(sha,str) and re.fullmatch(r'[0-9a-f]{64}',sha) is not None,
                'invalid historical SHA256: '+path)
    return payload

def resolve(req):
    require(set(req)=={'experiment_id','fusion_profile','rate','case','recovery'},'unexpected request keys')
    require(req['experiment_id'] in EXPERIMENTS and req['fusion_profile']=='lio-gnss-hf-i2nav-legacy-recovery' and req['rate']==1 and req['recovery']=='existing-normalized-only','unqualified profile/rate/recovery')
    c=req['case']
    require(c=={'dataset':'i2nav-robot','sequence':'building00','transport':'i2nav-1hz'},'unqualified case')
    s=case(c['dataset'],c['sequence']); tab=read(HERE/'recovery_catalog.json')
    require(tab['schema_version']==1,'unsupported recovery registry')
    entry=tab['entries'][c['dataset']+'/'+c['sequence']]
    require(entry['format']=='legacy-i2nav-normalized-v1' and entry['artifact']['name']==s['source']['normalized_artifact'],'recovery mapping mismatch')
    require(s['snapshot']==FROZEN,'decoder snapshot changed')
    return dict(**req,contract_key=s['contract_key'],decoder_revision=s['snapshot'],algorithm_revision=FROZEN,variant='recovery',gravity='baseline',cache_key=s['source']['normalized_cache_key'],artifact=entry['artifact'],historical_payload=validate_payload_lock(entry['historic_bundle_payload']),promotion=False)

PROJECTION="""root=pathlib.Path(os.environ['I2NAV_CONSUMER_VIEW'])
manifest=json.loads((root/'input-manifest.json').read_text())
cal=json.loads((root/'calibration.json').read_text())
assert manifest['dataset']=='i2nav-robot' and manifest['sequence']=='building00'
assert manifest['roles']=={'imu':'/livox/mid360/imu','lidar':'/livox/mid360/points','gnss':'/novatel/oem7/fix','gnss_secondary':'/ublox/f9p/fix'}
assert manifest['observation']['gnss_hz']==1 and manifest['observation']['lidar']=='livox_ros_driver2/msg/CustomMsg'
assert set(cal)=={'T_I_L','T_A_L','T_A_I','gnss_lever_I_m'}
roles=manifest['roles']
contract=dict(cal,imu_topic=roles['imu'],lidar_topic=roles['lidar'],gps_primary_topic=roles['gnss'],gps_secondary_topic=roles['gnss_secondary'])
inv=manifest['topic_inventory']
meta=dict(counts={k:v['count'] for k,v in inv.items()},start_ns=min(v['first_record_ns'] for v in inv.values()),end_ns=max(v['last_record_ns'] for v in inv.values())+1)
"""
def once(txt,old,new):
    require(txt.count(old)==1,'frozen source anchor changed: '+old[:50])
    return txt.replace(old,new,1)

def split(frozen):
    # Only adapt input projection and reference location; preserve all algorithm launch logic,
    # timing, metric formulas and original gates. No evaluator imports in replay.
    require(hashlib.sha256(frozen.encode()).hexdigest()==SCRIPT_SHA,'frozen replay source mismatch')
    txt=once(frozen,"root=pathlib.Path('i2nav_ready')",PROJECTION.rstrip())
    txt=once(txt,"contract=json.loads((root/'contract.json').read_text())\nmeta=json.loads((root/'conversion.json').read_text())\n","")
    require(txt.count("root/'bag'")==3,'bag path anchors changed')
    txt=txt.replace("root/'bag'","root/'sensors'")
    boundary='# Only now read evaluation truth. No truth-based estimator origin or initialization.\n'
    require(txt.count(boundary)==1,'shutdown boundary changed')
    replay,tail=txt.split(boundary)
    # Rehydrate exactly the frozen inputs/trajectory definitions and the saved runtime state.
    setup=txt[:txt.index('def stop(p):')]
    helper=txt[txt.index('def read_traj(name):'):txt.index("save('trajectory_stats.json'")]
    rehydrate="""from types import SimpleNamespace
runtime=json.loads((out/'runtime.json').read_text())
assert runtime['mode']==mode=='full' and runtime['rate']==rate==1. and runtime['variant']==variant=='recovery'
ready=runtime['ready'];survived=runtime['survived'];timed_out=runtime['timed_out']
player=SimpleNamespace(returncode=runtime['player_exit']) if runtime['player_exit'] is not None else None
exit_codes=runtime['node_exit_codes'];counts=collections.Counter(runtime['monitor_received'])
summary=json.loads((out/'adapter_summary.json').read_text())
"""
    ev=setup+rehydrate+helper+once(tail,"root/'truth_mid360_enu_flu.tum'","pathlib.Path(os.environ['I2NAV_REFERENCE_DIR'])/'truth_mid360_enu_flu.tum'")
    replay+="\nassert ready and survived and not timed_out and player is not None and player.returncode==0 and all(x==0 for x in exit_codes), 'replay runtime failed before evaluation'\n"
    for code in (replay,ev):compile(code,'generated-i2nav','exec')
    require("np.loadtxt(root/'truth" not in replay and 'I2NAV_REFERENCE_DIR' not in replay and 'truth_mid360_enu_flu.tum' not in replay,'reference leaked into replay')
    require('subprocess.Popen(' not in ev and 'rclpy.init()' not in ev,'evaluation contains replay launch')
    return replay,ev

def check_identity(plan,m):
    require(m['contract_key']==plan['contract_key'],'bundle contract mismatch')
    expected=validate_payload_lock(plan['historical_payload'])
    actual={k:v for k,v in m['files'].items() if k!='source-receipt.json'}
    missing=sorted(expected.keys()-actual.keys());extra=sorted(actual.keys()-expected.keys())
    changed=sorted(k for k in expected.keys() & actual.keys() if expected[k]!=actual[k])
    require(not (missing or extra or changed),f'historical normalized content mismatch: missing={missing} extra={extra} changed={changed}')

def recover(plan,bundle,store,view,out,mode):
    require(mode in ('artifact','cache'),'recovery source must be existing normalized')
    spec=case('i2nav-robot','building00')
    m=verify(spec,bundle);check_identity(plan,m)
    publish(spec,bundle,store)
    manifest_sha=digest(store/spec['contract_key']/'bundle-manifest.json')
    public=restore(spec,store,view);check_input(view)
    # Conversion start/end are derived from actual bag inventory, checked against historic converter.
    c=read(store/spec['contract_key']/'conversion.json'); inv=public['topic_inventory']
    require(c['start_ns']==min(v['first_record_ns'] for v in inv.values()) and c['end_ns']==max(v['last_record_ns'] for v in inv.values())+1,'timing projection mismatch')
    require(c['counts']=={k:v['count'] for k,v in inv.items()},'conversion counts mismatch')
    write(out/'cache-receipt.json',dict(experiment_id=plan['experiment_id'],contract_key=spec['contract_key'],scope='cross-run-existing-normalized-then-local-cas',source=mode,source_run=plan['artifact']['run_id'] if mode=='artifact' else None,source_artifact=plan['artifact'] if mode=='artifact' else None,legacy_cache_key=plan['cache_key'],manifest_sha256=manifest_sha,local_publish=True,warm_restore=True,verified_payload=True,historical_payload_equal=True,provider_called_on_restore=False,reference_excluded=True))
    write(out/'input-manifest.json',public)

def validate(plan,store,view,out):
    from collections import Counter
    s=case('i2nav-robot','building00')
    m=verify(s,store/s['contract_key']);check_identity(plan,m);check_input(view)
    receipt=read(out/'cache-receipt.json')
    require(receipt['manifest_sha256']==digest(store/s['contract_key']/'bundle-manifest.json'),'cache changed during replay')
    runtime=read(out/'runtime.json');g=read(out/'gates.json');summary=read(out/'adapter_summary.json');accuracy=read(out/'accuracy.json')
    require(runtime['mode']=='full' and runtime['rate']==1 and runtime['variant']=='recovery' and all(g.values()),'legacy full-run gates failed')
    require(accuracy['status']=='diagnostic' and accuracy['common_samples']>=10800,'missing evaluation')
    # Inspect actual HF buffered-factor logs using existing P1-05 parser.
    sys.path.insert(0,str(HERE.parent/'p1/repeat'))
    from report import factor_trace
    rows,_,counts,_=factor_trace(out/'hf.log','i2nav-robot')
    max_dt=max(abs(r[4]) for r in rows if r[2]=='buffered')
    bad=sum(n for k,n in counts.items() if not k.endswith(':buffered'))
    a=dict(counts=counts,association_rejects=bad,max_abs_buffered_dt_s=max_dt,association_pass=bad==0 and max_dt<=.0250001 and counts.get('LioAbsolute:buffered')==summary['lio_submitted'] and counts.get('OEM7_position:buffered')==summary['gnss_submitted'])
    write(out/'association_audit.json',a)
    require(a['association_pass'],'factor association audit failed')
    write(out/'execution-receipt.json',dict(experiment_id=plan['experiment_id'],dataset='i2nav-robot',sequence='building00',contract_key=s['contract_key'],replay_pass=True,evaluation_pass=True,association_pass=True,heading_locked=summary['heading_locked'],monitor_received=runtime['monitor_received'],exact_callbacks=None,callback_scope='legacy monitor counts and full-run gates, not B1 four exact internal callback traces',lio_received=summary['lio_received'],lio_submitted=summary['lio_submitted'],gnss_submitted=summary['gnss_submitted'],reference_scope=m['reference_scope'],promotion=False))
    write(out/'evaluation.json',dict(dataset='i2nav-robot',sequence='building00',scope=m['reference_scope'],metrics=accuracy,reference_sha256=m['files']['reference/truth_mid360_enu_flu.tum']))

def main():
    p=argparse.ArgumentParser()
    p.add_argument('action',choices=('plan','split','recover','validate'))
    p.add_argument('--request',type=Path,default=HERE/'i2nav-request.json')
    p.add_argument('--frozen',type=Path,default=Path('i2nav/hf_short.py'))
    p.add_argument('--generated',type=Path,default=Path('runner-generated'))
    p.add_argument('--bundle',type=Path,default=Path('dataset-work/bundle'))
    p.add_argument('--store',type=Path,default=Path('runner-store'))
    p.add_argument('--view',type=Path,default=Path('runner-input'))
    p.add_argument('--out',type=Path,default=Path('evidence/i2nav-b2'))
    p.add_argument('--recovery')
    a=p.parse_args();plan=resolve(read(a.request))
    require(os.environ.get('CASE_KEY',plan['contract_key'])==plan['contract_key'],'plan key changed')
    if a.action=='plan':
        write(a.out/'resolved-plan.json',plan)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:
                for k,v in dict(key=plan['contract_key'],snapshot=plan['decoder_revision'],cache_key=plan['cache_key'],artifact_id=plan['artifact']['id'],artifact_name=plan['artifact']['name'],artifact_run=plan['artifact']['run_id'],artifact_digest=plan['artifact']['digest']).items():f.write(f'{k}={v}\n')
    elif a.action=='split':
        replay,evaluator=split(a.frozen.read_text());a.generated.mkdir(exist_ok=False)
        (a.generated/'replay.py').write_text(replay);(a.generated/'evaluator.py').write_text(evaluator)
        write(a.out/'runner-source.json',dict(frozen_sha256=digest(a.frozen),replay_sha256=digest(a.generated/'replay.py'),evaluator_sha256=digest(a.generated/'evaluator.py'),split_after_shutdown=True))
    elif a.action=='recover':recover(plan,a.bundle,a.store,a.view,a.out,a.recovery)
    else:validate(plan,a.store,a.view,a.out)
if __name__=='__main__':main()
