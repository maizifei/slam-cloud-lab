"""Actual new executable fail-closed checks, before initializing graph."""
import json,sys,subprocess,hashlib
from pathlib import Path
H=Path(__file__).resolve().parent;C=H/'CONTRACT.json';c=json.loads(C.read_text())
exe,out=map(Path,sys.argv[1:]);out.mkdir(parents=True,exist_ok=True)
joint=['adapter.enable_gnss:=true','adapter.enable_map:=true','adapter.map_recorded_prior_only:=true','adapter.joint_map_enu_mode:=dataset_joint']
g=hashlib.sha256(C.read_bytes()).hexdigest();t=c['gnss_cdr_sha256'];v=joint+['adapter.joint_georef_sha256:='+g,'adapter.joint_gnss_tape_sha256:='+t]
cases={'bad_geo':(joint+['adapter.joint_georef_sha256:=wrong','adapter.joint_gnss_tape_sha256:='+t],'Map4W exact diagnostic georef/CDR mismatch'),'bad_tape':(joint+['adapter.joint_georef_sha256:='+g,'adapter.joint_gnss_tape_sha256:=wrong'],'Map4W exact diagnostic georef/CDR mismatch'),'legacy_anchor':(v+['adapter.map_b1_report_sha256:='+c['query_shadow_sha256']],'Map-1-C2 B1 receipt mismatch'),'old_map_only_diagnostic':(v+['adapter.map_b1_report_sha256:='+c['query_shadow_sha256'],'adapter.map_anchor_mode:=dataset_diagnostic'],'diagnostic anchor scope mismatch')}
for n,(params,msg) in cases.items():
    cmd=[str(exe),'--ros-args']
    for v in params:cmd+=['-p',v]
    r=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=25);(out/(n+'.txt')).write_text(r.stdout)
    assert r.returncode==1 and msg in r.stdout,(n,r.returncode,r.stdout[-1500:])
(out/'negative-start.json').write_text(json.dumps({k:True for k in cases},indent=2)+'\n')
