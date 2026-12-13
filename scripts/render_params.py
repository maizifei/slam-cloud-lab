#!/usr/bin/env python3
import sys,yaml
from pathlib import Path
cfg=yaml.safe_load(Path(sys.argv[1]).read_text())
assert cfg['coupling']=='absolute_pose' and cfg['initialize']['method']=='motion_heading'
a=cfg['initialize'];f=cfg['frames'];l=cfg['lio'];g=cfg['gnss']
params={'common_params':{'verbosity':0,'odomNotJumpAtStart':False,'logRealTimeStateToMemory':False,'logLatencyAndUpdateDurationToMemory':False},
'extrinsics':{'worldFrame':'hf_world','odomFrame':'hf_odom','imuFrame':'imu','baseLinkFrame':'base_center','initializeZeroYawAndPositionOfFrame':'imu'},
'name_ids':{'referenceFrameAligned':'_holistic_fusion_aligned','sensorFrameCorrected':'_corrected'},
'adapter':{'antenna':f['t_imu_antenna_m'],'base':f['t_imu_base_m'],'pose_sigma':l['pose_sigma'],'align_sigma':l['initial_reference_alignment_sigma'],
'walk':l['reference_alignment_random_walk'],'min_sigma':g['min_sigma_enu_m'],'fallback_sigma':g['fallback_sigma_enu_m'],
'min_samples':a['minimum_fixed_samples'],'min_span':a['minimum_horizontal_span_m'],'max_rmse':a['max_horizontal_fit_rmse_m'],
'max_yaw_delta_deg':a['max_subwindow_yaw_difference_deg'],'max_dt':a['max_pair_time_difference_s'],
'recovery':g['recovery_consecutive_fixes'],'lio_huber':l['huber_k'],'gnss_huber':g['huber_k'],'output_dir':sys.argv[3]}}
variant=sys.argv[4] if len(sys.argv)>4 else 'baseline'
c1_probe=variant.endswith('_c1_probe')
c1_diag=c1_probe or variant.endswith('_c1')
if c1_diag:
    variant=variant.removesuffix('_c1_probe' if c1_probe else '_c1')
    if variant not in ('tilt_hold','tilt_hold_recovery_hybrid_txyztight','tilt_hold_recovery_hybrid_txyztight_v1'):
        raise ValueError('C1 diagnostic variant unsupported')
    if c1_probe and variant!='tilt_hold_recovery_hybrid_txyztight_v1':
        raise ValueError('C1 probe requires V1 baseline')
# C3-B1: preserve the exact E2 GNSS/Hold/phase configuration; only
# inter-reference-key constraint noise changes. Zero vector selects HF's
# existing Constrained::MixedSigmas branch (not a zero Gaussian).
post_lock_walk=None
combined_vertical=False
if variant.endswith('_txyztight_v1'):
    combined_vertical=True
    variant=variant.removesuffix('_v1')
for suffix,walk in (('_txytight',[.0001,.0001,.001,.003,.003,.05]),
                    ('_tztight',[.0001,.0001,.001,.03,.03,.005]),
                    ('_txyztight',[.0001,.0001,.001,.003,.003,.005])):
    if variant.endswith(suffix):
        variant=variant[:-len(suffix)]
        if variant not in ('tilt_hold_recovery_hybrid','tilt_hold_recovery_phase_minus','tilt_hold_recovery_phase_plus'):
            raise ValueError('C3-B2/B3 only for E2 phase variants')
        post_lock_walk=walk
        variant += '_yawtight'
        break
walk_override=None
for suffix,walk in (('_yawtight',[0.0001,0.0001,0.001,0.03,0.03,0.05]),
                    ('_deterministic',[0.,0.,0.,0.,0.,0.])):
    if variant.endswith(suffix):
        variant=variant[:-len(suffix)]
        if variant not in ('tilt_hold_recovery_hybrid','tilt_hold_recovery_phase_minus','tilt_hold_recovery_phase_plus'):
            raise ValueError('C3-B walk override only for E2 recovery phase variants')
        walk_override=walk
        break
# C3 changes only fixed-lag duration for nominal and positive-phase E2.
lag_override=None
for suffix,lag in (('_lag1',1.0),('_lag4',4.0)):
    if variant.endswith(suffix):
        variant=variant[:-len(suffix)]
        if variant not in ('tilt_hold_recovery_hybrid','tilt_hold_recovery_phase_plus'):
            raise ValueError('C3 lag override only for nominal or positive-phase recovery')
        lag_override=lag
        break

if variant=='tilt_walk':
    params['adapter']['walk']=[0.0001,0.0001,*params['adapter']['walk'][2:]]
elif variant in ('tilt_hold','tilt_hold_time_gate','tilt_hold_innovation','tilt_hold_recovery','tilt_hold_recovery_raw_clock','tilt_hold_tape','tilt_hold_recovery_boundary','tilt_hold_recovery_hybrid','tilt_hold_recovery_phase_minus','tilt_hold_recovery_phase_plus','tilt_hold_recovery_vertical'):
    params['adapter']['walk']=[0.0001,0.0001,*params['adapter']['walk'][2:]]
    params['adapter']['alignment_policy']='hold'
    if variant=='tilt_hold_time_gate': params['adapter']['factor_delay_s']=0.030
    if variant=='tilt_hold_innovation': params['adapter']['gnss_quality_mode']='innovation'
    if variant in ('tilt_hold_recovery','tilt_hold_recovery_raw_clock','tilt_hold_recovery_boundary','tilt_hold_recovery_hybrid','tilt_hold_recovery_phase_minus','tilt_hold_recovery_phase_plus','tilt_hold_recovery_vertical'): params['adapter']['gnss_quality_mode']='recovery'
    if variant=='tilt_hold_recovery_raw_clock': params['adapter']['hold_clock_mode']='raw_eligible'
    if variant=='tilt_hold_recovery_boundary': params['adapter']['force_outage_boundary_keyframe']=True
    if variant in ('tilt_hold_recovery_hybrid','tilt_hold_recovery_phase_minus','tilt_hold_recovery_phase_plus','tilt_hold_recovery_vertical'):
        params['adapter']['hold_clock_mode']='raw_entry_trusted_exit'
    if variant=='tilt_hold_recovery_phase_minus': params['adapter']['reference_phase_shift_s']=-2.5
    if variant=='tilt_hold_recovery_phase_plus': params['adapter']['reference_phase_shift_s']=2.5
    if variant=='tilt_hold_recovery_vertical': params['adapter']['vertical_weight_enabled']=True
    if variant=='tilt_hold_tape':
        tape=yaml.safe_load((Path(sys.argv[1]).parent/'run11_hold_tape.yaml').read_text())
        assert tape['sequence']=='construction_seq2'
        params['adapter']['hold_clock_mode']='diagnostic_tape'
        params['adapter']['hold_tape_s']=tape['intervals_s']
elif variant=='rigid_walk':
    params['adapter']['walk']=[0.0001,0.0001,0.0002,0.001,0.001,0.002]
elif variant=='single_alignment':
    params['graph_params']={'createReferenceAlignmentKeyframeEveryNSeconds':10000.0}
elif variant=='time_gate':
    params['adapter']['factor_delay_s']=0.030
elif variant=='single_alignment_time_gate':
    params['graph_params']={'createReferenceAlignmentKeyframeEveryNSeconds':10000.0}
    params['adapter']['factor_delay_s']=0.030
elif variant in ('hold','posterior','split_hold','long30','long60','long120'):
    params['adapter']['alignment_policy']='long' if variant.startswith('long') else variant
    if variant.startswith('long'): params['adapter']['anchor_window_s']=float(variant[4:])
elif variant!='baseline':
    raise ValueError(f'unknown variant {variant}')
if lag_override is not None:
    params.setdefault('graph_params',{})['realTimeSmootherLag']=lag_override
if walk_override is not None:
    params['adapter']['walk']=walk_override
if post_lock_walk is not None:
    params['adapter']['post_lock_walk']=post_lock_walk
if combined_vertical:
    assert post_lock_walk==[.0001,.0001,.001,.003,.003,.005]
    params['adapter']['vertical_weight_enabled']=True
    params['adapter']['allow_phase_vertical_combination']=True
if c1_diag:
    params['adapter']['c1_diagnostics']=True
if c1_probe:
    params['adapter']['c1_probe_rejected_entry']=True
Path(sys.argv[2]).write_text(yaml.safe_dump({'/rtk_hf_estimator':{'ros__parameters':params}}))
