"""Prepare frozen isolated candidate/configs and evaluate runtime only, not accuracy."""
import argparse,json,math,re,subprocess
from pathlib import Path
import numpy as np
import yaml
from consumer_audit import read,write,digest,need,calibration,COUNTS
from patch_ouster import POLICIES
ROOT=Path(__file__).resolve().parents[3]
REQ=ROOT/'v2/data/fpv2/c3bb-request.json'
SCAN=re.compile(r'FPV2_SCAN policy=(\w+) header=([\d.]+) start=([\d.]+) end=([\d.]+) last=([\d.]+) max=([\d.]+) points=(\d+)')
def validate(view,norm,r):
    cr=read(ROOT/r['candidate_request'])
    q=read(norm/'qualification.json');c=read(norm/'conversion.json')
    need(q['normalization_pass'] and q['reference_isolation_pass'] and q['contract_key']==cr['candidate_contract_key'] and q['counts']==COUNTS and c['semantic_readback_equal'] and c['source_ordered_sha256']==c['readback_ordered_sha256']==cr['candidate_ordered_sha256'],'normalization semantic lock failed')
    m=read(view/'input-manifest.json')
    need(m['contract_key']==cr['candidate_contract_key'] and set(m['topic_inventory'])==set(COUNTS),'view contract mismatch')
    need(set(x.name for x in view.iterdir())=={'sensors','calibration.json','input-manifest.json'},'unexpected consumer view')
    for name,h in m['files'].items():need(digest(view/name)==h,'candidate input digest mismatch')
    return m
def prepare(view,norm,src,out,r):
    m=validate(view,norm,r)
    cfg=src/'src/super_lio/config/NTU.yaml'
    need(digest(cfg)==r['ntu_config_sha256'],'NTU config digest changed')
    cal=calibration(read(view/'calibration.json'))
    need(cal['consumer_T_I_L_translation_m']==[-0.006253,0.011775,-0.007645],'unexpected extrinsic')
    template=yaml.safe_load(cfg.read_text())
    p=template['/**']['ros__parameters']
    need((p['lio.sensor.lidar_type'],p['lio.sensor.filter_rate'],p['lio.sensor.blind'],p['lio.sensor.maxrange'])==(7,3,2,150),'NTU Ouster params changed')
    common={'lio.ros.lidar_topic':r['lidar_topic'],'lio.ros.imu_topic':r['imu_topic'],'lio.extrinsic.lidar_imu':cal['consumer_T_I_L_translation_m']+cal['consumer_T_I_L_rotation_row_major'],'lio.hash_map.hash_capacity':r['capacity'],'lio.output.map':False,'lio.output.dense':False}
    p.update(common)
    for policy in POLICIES:
        d=out/policy;d.mkdir(parents=True,exist_ok=True)
        p['lio.sensor.ouster_time_policy']=policy
        (d/'super_lio.yaml').write_text(yaml.safe_dump(template,sort_keys=False))
    write(out/'resolved-plan.json',dict(request=r,input_manifest=m,calibration=cal,common_overrides=common,config_sha256={policy:digest(out/policy/'super_lio.yaml') for policy in POLICIES},scope='three LIO-only diagnostic arms; same sensor view, no GNSS/HF/reference/accuracy'))
def metrics(d,policy,r):
    codes=read(d/'runtime.json') if (d/'runtime.json').exists() else {}
    graph=read(d/'startup_gate.json') if (d/'startup_gate.json').exists() else {}
    log=(d/'lio.log').read_text(errors='replace') if (d/'lio.log').exists() else ''
    scans=SCAN.findall(log);hdr=[];errors=[];late=[]
    for name,h,s,e,l,m,n in scans:
        h,s,e,l,m=map(float,(h,s,e,l,m))
        hdr.append(h);late.append(m-l)
        dur=l if policy=='legacy_last_start' else m
        expected_start=h-m if policy=='max_end' else h
        expected_end=h if policy=='max_end' else h+dur
        errors.append(name!=policy or int(n)<=0 or l>m+1e-8 or abs(expected_start-s)>2e-6 or abs(expected_end-e)>2e-6)
    p=d/'trajectory.tum';rows=[];malformed=0
    if p.exists():
        for line in p.read_text().splitlines():
            try:
                row=[float(x) for x in line.split()]
                if len(row)!=8 or not all(math.isfinite(x) for x in row):raise ValueError
                rows.append(row)
            except ValueError:malformed+=1
    a=np.asarray(rows).reshape((-1,8));n=len(a);dt=np.diff(a[:,0]);step=np.linalg.norm(np.diff(a[:,1:4],axis=0),axis=1)
    span=float(a[-1,0]-a[0,0]) if n else 0.
    gap=float(dt.max()) if len(dt) else None
    jump=float(step.max()) if len(step) else None
    quat_error=float(np.max(abs(np.linalg.norm(a[:,4:8],axis=1)-1))) if n else None
    scan_pass=len(hdr)>=r['min_received_scans'] and len(hdr)<=800 and len(set(hdr))==len(hdr) and not any(errors) and bool(np.all(np.diff(hdr)>0))
    runtime_pass=bool(codes.get('replay_exit')==0 and codes.get('pre_replay_live') and codes.get('post_replay_live') and graph.get('qualification_pass') and scan_pass and n>=r['min_poses'] and malformed==0 and span>=r['min_span_s'] and np.all(dt>0) and gap is not None and gap<=r['max_pose_gap_s'] and jump is not None and jump<=r['max_step_m'] and quat_error is not None and quat_error<.01 and np.max(np.linalg.norm(a[:,1:4],axis=1))<1000)
    return dict(policy=policy,runtime_pass=runtime_pass,scan_timing_pass=scan_pass,scans=len(hdr),timing_error_frames=sum(errors),mean_last_to_max_ms=float(np.mean(late)*1000) if late else None,poses=n,malformed=malformed,span_s=span,max_gap_s=gap,max_step_m=jump,quat_error=quat_error,path_length_m=float(step.sum()),end_position_m=a[-1,1:4].tolist() if n else None,init_kf='KF init done' in log,init_map='Map init done' in log,graph_qualified=graph.get('qualification_pass',False),exit_codes=codes)
def evaluate(view,norm,out,r):
    m=validate(view,norm,r);need(m==read(out/'resolved-plan.json')['input_manifest'],'input changed during replay')
    arms={p:metrics(out/p,p,r) for p in POLICIES}
    q=all(arms[p]['runtime_pass'] for p in ('max_start','max_end'))
    write(out/'qualification.json',dict(experiment_id=r['experiment_id'],qualification_pass=q,corrected_runtime_gate_pass=q,legacy_diagnostic_only=True,arms=arms,header_origin_confirmed=False,promotion=False,accuracy_evaluated=False,algorithm_run=any(a["scans"]>0 for a in arms.values())))
    if not q:raise SystemExit('one or both corrected runtime arms not qualified; inspect evidence')
def main():
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['prepare','evaluate']);p.add_argument('--view',type=Path,required=True);p.add_argument('--normalization',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    r=read(REQ)
    need(r['policies']==list(POLICIES) and not r['promotion'] and not r['header_origin_confirmed'],'request invalid')
    if a.stage=='prepare':prepare(a.view,a.normalization,a.source,a.out,r)
    else:evaluate(a.view,a.normalization,a.out,r)
if __name__=='__main__':main()
