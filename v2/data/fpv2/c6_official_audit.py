import pathlib,json,numpy as np
from scipy.spatial.transform import Rotation
P=pathlib.Path
out={'sources':['https://fusionportable.github.io/dataset/fusionportable_v2/','https://fusionportable.github.io/dataset/fusionportable_v2_calib/','https://arxiv.org/html/2404.08563v2'],'platform_calibration':{'handheld':'20230403_calib','ugv':'20230426_calib','vehicle':'20230618_calib','legged':'20230912_calib'},'lidar':{'header':'scan_end','point_time_unit':'ns','consumer_policy':'max_end','offset_origin_verified':False},'reference':{},'transforms':{},'gnss_physical_lever_verified':False,'published_reference_point_verified':False,'executable':False}
inv=json.loads(P('v2/data/fpv2/c6a-source-inventory.json').read_text())
for a in inv['archives']:
    s=a['sequence'];p=s.split('_')[0]
    kind='tracker' if p in ('handheld','legged') or s.startswith('ugv_transition') else 'raw_gnss' if s in ('vehicle_street00','vehicle_tunnel00') else 'fast_lio2' if s=='vehicle_multilayer00' else 'ins'
    out['reference'][s]={'source':kind,'position_source_independent_of_gnss':kind=='tracker','orientation_truth':kind=='ins','calibration_revision':out['platform_calibration'][p],'reference_point':'unverified','formal_accuracy_admitted':False,'time_alignment':'SLAM-assisted offset and spline resampling' if kind=='tracker' else 'published processing'}
assert len(out['reference'])==27
for f in P('prior').rglob('qualification.json'):
    q=json.loads(f.read_text())
    if q.get('task')=='B2':
        files=[x for x in q['files'] if x['path'].startswith('20230426_calib/')]
        assert files
        out['ugv_calibration_files']=[{k:x[k] for k in ('path','sha256','md5','bytes')} for x in files]
        out['ugv_yaml_evidence']=[x for x in files if any(k in x['path'].lower() for k in ('ouster','3dm','body_imu','leica','frame_cam00'))]
    elif q.get('sequence') in ('ugv_parking03','ugv_transition00'):
        edges=q['bags'][0]['audit']['topics']['/tf_static']['static_tf_edges']
        def T(a,b):
            e=edges[a+' -> '+b];assert e['max_translation_change']<1e-8 and e['max_quaternion_sign_invariant_change']<1e-8
            m=np.eye(4);m[:3,:3]=Rotation.from_quat(e['quaternion']).as_matrix();m[:3,3]=e['translation'];return m
        I_L=np.linalg.inv(T('ouster00','ouster00_imu'))
        I_C=I_L@T('ouster00','frame_cam00')
        I_B=I_C@T('frame_cam00','body_imu')
        I_P=I_B@T('body_imu','leica_marker')
        I_N=I_C@T('frame_cam00','3dm_imu')
        out['transforms'][q['sequence']]={k:v.tolist() for k,v in dict(T_I_L=I_L,T_I_B=I_B,T_I_P=I_P,T_I_3dm=I_N).items()}
assert len(out['transforms'])==2 and out['ugv_calibration_files']
for k in out['transforms']['ugv_parking03']:
    assert np.allclose(out['transforms']['ugv_parking03'][k],out['transforms']['ugv_transition00'][k],atol=1e-8)
out['bag_tf_cross_sequence_pass']=True
out['yaml_tf_equivalence_verified']=False
out['evaluation_policy']='tracker position only; compare published reference point hypotheses without selecting by error; no reference in estimator; freeze point convention before formal metrics'
P('f1e.json').write_text(json.dumps(out,indent=2))
print(json.dumps({k:v for k,v in out.items() if k not in ('ugv_yaml_evidence','ugv_calibration_files','reference')}))
