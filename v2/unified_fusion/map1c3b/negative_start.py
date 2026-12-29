"""Actual candidate executable must fail closed before graph startup."""
import pathlib,subprocess,sys,json
exe,out=map(pathlib.Path,sys.argv[1:]);out.mkdir(exist_ok=True,parents=True)
g='692019aeb870a8aed4372943174fa3f378df0867d2ce796fb0e893d64cd27056'
t='b4e0d352efdb0758ec68e91e022898cd0520ded2d2be96ac6e99d22013ae72a9'
b='41a327a965ae63fd3bdca12609200f28e5105e6b58eca5c74a06c2ddd9d97d81'
joint=['adapter.enable_map:=true','adapter.enable_gnss:=true','adapter.map_recorded_prior_only:=true','adapter.joint_map_enu_mode:=joint']
valid=joint+['adapter.joint_georef_sha256:='+g,'adapter.joint_gnss_tape_sha256:='+t,'adapter.map_b1_report_sha256:='+b]
cases={
 'implicit_dual':(joint[:3],'Map-1-C2 requires one explicit map mode'),
 'joint_no_gnss':([joint[0],'adapter.enable_gnss:=false',*joint[2:]],'C3 requires GNSS'),
 'fixture_conflict':(joint+['adapter.map_fixture_only:=true'],'C3 requires GNSS'),
 'anchor_only_with_map':(joint[:3]+['adapter.joint_map_enu_mode:=anchor_only'],'C3 invalid explicit'),
 'bad_georef':(joint+['adapter.joint_georef_sha256:=wrong','adapter.joint_gnss_tape_sha256:='+t],'C3 physical georef or GNSS tape receipt mismatch'),
 'bad_tape':(joint+['adapter.joint_georef_sha256:='+g,'adapter.joint_gnss_tape_sha256:=wrong'],'C3 physical georef or GNSS tape receipt mismatch'),
 'bad_anchor_receipt':(valid[:-1]+['adapter.map_b1_report_sha256:=wrong'],'Map-1-C2 B1 receipt mismatch'),
 'incompatible_policy':(valid+['adapter.gnss_gate_profile:=native_10hz','adapter.gnss_rate_hz:=10.0'],'C3 incompatible frozen source/lever/timing/quality policy')
}
results={}
for name,(params,msg) in cases.items():
    cmd=[str(exe),'--ros-args']
    for v in params:cmd+=['-p',v]
    r=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=25)
    (out/(name+'.txt')).write_text(r.stdout)
    assert r.returncode==1 and msg in r.stdout,(name,r.returncode,r.stdout[-1500:])
    results[name]=True
(out/'negative-start.json').write_text(json.dumps(results,indent=2)+'\n')
