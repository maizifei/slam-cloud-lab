"""Artifact-based dataset admission audit: never declassifies missing prerequisites."""
import json,sys
from pathlib import Path
import numpy as np
def r(p):return json.loads(p.read_text())
def geometry(dataset,h,s):
    a=r(h/'arm/H0-report.json');b=r(s/'comparison.json');q=r(h/'arm/input.json')
    assert a['dataset']==b['dataset']==dataset and a['raw_imu_callback_exact'] and a['lio_pose_callback_exact'] and a['bag_CDR_exact'] and a['all_absolute_sources_off'] and b['same_exact_roster_and_seed']
    imu=next(x for k,x in q.items() if 'imu' in k);t=np.array(imu['header_ns'],np.int64);gap=int(np.diff(t).max())
    assert gap==a['source_plan']['raw_gap_max_ns'] and len(t)==a['source_plan']['raw_imu_count']
    cases={k:{'attempted':v['attempted'],'accepted':v['accepted'],'max_edge_inclusive_map_outage_s':v['postseed_outage_edge_inclusive_max_s']} for k,v in b['cases'].items()}
    blockers=['GNSS not present in qualified H0 input','physical IMU axes and scale/startup not certified','independent reference/frame and real online map admission needed']
    if a['hf_max_output_gap_s']>.2:blockers.append('native IMU gaps and HF output gap exceed 0.2 s continuity guard; no synthetic IMU')
    return dict(dataset=dataset,track='geometry-only',actual_LIO_factors=a['actual_graph_factors']['LioAbsolute'],max_native_IMU_gap_s=gap/1e9,max_HF_output_gap_s=a['hf_max_output_gap_s'],map_geometry_attempts=cases,existing_H0_replay_verified=True,full_joint_admitted=False,blockers=blockers,next='qualify native IMU physical settings and independent prior-map/local-to-reference contract; then map-only paired fusion replay')
def mag(campus,circle):
    out={}
    for mode,root in [('campus',campus),('circle',circle)]:
        a=r(root/'fusion-result.json');b=r(root/'bundle.json');f=r(root/'fusion-accuracy.json')
        assert a['mode']==mode and a['alive'] and a['finite'] and a['monotonic'] and b['common_verifier_pass'] and b['reference_excluded'] and not b['promotion']
        assert not a['reference_used'] and not b['calibration_verified'] and a['zero_lever_arm_assumed']
        out[mode]=dict(scans=a['scans'],imu=a['imu'],GNSS_input=a['gnss'],GNSS_factors=a['hf']['gnss_submitted'],heading_locked=a['hf']['heading_locked'],all_runtime_gates=all(a['gates'].values()),reference_frame_verified=f.get('reference_pose_frame_verified',False),absolute_geographic_metrics=f.get('absolute_geographic_metrics',False))
    return dict(dataset='MAG4D',track='GNSS/LIO/HF historical runtime',sequences=out,full_joint_admitted=False,blockers=['cross-session independent PLY map and query overlap not proven by these artifacts','map-to-ENU CRS/height/physical lever arm not certified','independent reference pose frame not certified','Circle did not lock GNSS'],next='lock source-only PLY from alternate traversal; establish overlap and independent map-to-ENU survey/physical antenna/frame qualification')
def fpv2(*roots):
    out={};shared=None;lock=None
    for mode,root in zip(('B','C1','C2'),roots):
        a=r(root/'f2a2/qualification.json');b=r(root/'c6-evidence/qualification.json')
        assert b['sequence']=='ugv_transition00' and b['payload_verified'] and b['normalization_pass'] and b['conversion']['semantic_readback_equal']
        assert a['recorded_lio'] and not a['formal_admission'] and a['arms'][mode]['pass_runtime'] and a['arms'][mode]['association_gate']
        if shared is None:shared=a['counts'];lock=b['source_lock']
        assert a['counts']==shared and b['source_lock']==lock
        out[mode]=a['arms'][mode]['summary']
    return dict(dataset='FusionPortableV2',sequence='ugv_transition00',track='recorded-LIO/GNSS/HF paired runtime',input_counts=shared,arms=out,raw_source_sha256=lock['sha256'],full_joint_admitted=False,blockers=['same-scene independent source map and cross-session overlap not established in evidence','map/ENU tie and sensor reference-point/antenna extrinsic not certified','independent absolute ground truth not qualified'],next='verify official alternative-session map asset/overlap, CRS/height and antenna geometry without using query reference for calibration')
if __name__=='__main__':
    case,out,*paths=sys.argv[1:];paths=list(map(Path,paths))
    result=geometry(case,*paths) if case in ('D03','D04') else mag(*paths) if case=='MAG4D' else fpv2(*paths)
    result.update(stage='Map-5-A-archived-evidence-admission',archive_only=True,no_new_fusion_replay=True,promotion=False)
    dst=Path(out);dst.mkdir(parents=True,exist_ok=True);(dst/'admission-report.json').write_text(json.dumps(result,indent=2)+'\n');print(result,flush=True)
