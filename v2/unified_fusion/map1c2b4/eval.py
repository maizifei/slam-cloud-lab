#!/usr/bin/env python3
"""Fixed gauge, sparse independently surveyed checkpoint evaluation. Offline only."""
import csv, json, sys
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent / 'p3ar1'))
sys.path.insert(0, str(HERE.parent / 'map0'))
import receipt
import audit_construction as source

def read(p):
    return json.loads(p.read_text())

def ns(s):
    return int(Decimal(s) * 10**9)

def load_tape(p, integer=False):
    rows = [r.split() for r in p.read_text().splitlines() if r.strip() and not r.startswith('#')]
    t = np.array([int(r[0]) if integer else ns(r[0]) for r in rows], dtype=np.int64)
    v = np.array([r[1:] for r in rows], dtype=float)
    assert v.shape == (len(t), 7) and np.isfinite(v).all() and np.all(np.diff(t)>0)
    assert np.max(np.abs(np.linalg.norm(v[:,3:],axis=1)-1)) < (2e-4 if integer else 1e-5)
    return t, v

def interp(t, v, q):
    j = int(np.searchsorted(t,q))
    if j < len(t) and t[j] == q:
        return v[j,:3], Rotation.from_quat(v[j,3:]), 0, 0
    assert 0<j<len(t), ('outside trajectory',q)
    lo, hi = int(q-t[j-1]), int(t[j]-q)
    # Same fixed gate for all arms; 100 ms endpoint limit from survey reference contract.
    assert max(lo,hi) <= 100_000_000 and lo+hi <= 150_000_000, (q,lo,hi)
    w=lo/(lo+hi)
    return (1-w)*v[j-1,:3]+w*v[j,:3], Slerp([0,1],Rotation.from_quat(v[j-1:j+1,3:]))([w])[0],lo,hi

def metric(rows):
    v=np.array([r['residual_utm_m'] for r in rows])
    xy=np.linalg.norm(v[:,:2],axis=1); z=np.abs(v[:,2]); xyz=np.linalg.norm(v,axis=1)
    rms=lambda a:float(np.sqrt(np.mean(a*a)))
    return dict(n=len(rows),horizontal_rmse_m=rms(xy),vertical_rmse_m=rms(z),xyz_rmse_m=rms(xyz),
                xyz_median_m=float(np.median(xyz)),xyz_max_m=float(np.max(xyz)),mean_signed_utm_m=v.mean(axis=0).tolist())

def run(restore, official, out):
    lock=read(HERE/'artifacts-lock.json')
    for k,v in lock.items(): receipt.tree(v,restore/k)
    fixed=source.fetch('fixed',restore)
    pair=read(restore/'paired/paired-report.json')
    reports={k:read(restore/k/'arm/m_report.json') for k in ('H2','M025','M050')}
    assert pair['passed'] and pair['same_raw_sensor_cdr_all_arms'] and pair['gnss_off'] and pair['no_trajectory_alignment'] and not pair['promotion']
    assert all(r['passed'] and r['gnss_off'] and r['summary']['lio_submitted']==5864 and r['summary']['gnss_submitted']==0 for r in reports.values())
    assert reports['H2']['map_off'] and all(reports[k]['factors']['MapAbsolute']==547 and reports[k]['same_run_binding'] for k in ('M025','M050'))
    assert all(receipt.sha(restore/k/'arm/shared_receipt.json')==pair['shared_receipt_sha256'] for k in reports)
    ref=read(ROOT/'v2/map/c0b3c-reference-result.json')
    req=read(ROOT/'v2/map/a2c0b3c-reference-request.json')
    b1=read(HERE.parent/'map1c2b/B1_CI_REPORT.json')
    assert ref['reference_inputs_verified'] and ref['reference_preflight_pass'] and not ref['query_pose_fit']
    assert ref['map_sha256']==b1['map_sha256']==source.LOCK['map_sha256']
    assert ref['official_revision']==source.LOCK['official']['revision']
    assert set(ref['map_fit_control_ids']).isdisjoint(ref['map_validation_control_ids'])
    assert b1['reference_free_geometry_gate_pass'] and not b1['query_truth_read']
    for i in (1,2):
        assert ref[f'seq{i}_csv_sha256']==source.LOCK['official']['sha256'][f'construction_seq{i}']
    source.controls('construction_seq1',official)
    controls=source.controls('construction_seq2',official)
    assert len(controls)==16 and len({c['point_id'] for c in controls})==16
    U=np.array(ref['map_gravity_aligned_T_utm_map'])
    O=np.array(b1['T_map_recorded_lio'])
    W=np.array(reports['M025']['T_map_world'])
    binding_diff=float(np.max(np.abs(W-np.array(reports['M050']['T_map_world']))))
    assert binding_diff<1e-5
    lever=np.array(req['base_center_in_imu_m'])
    source.ck(fixed/'sensor/local.txt',source.LOCK['local_sha256'])
    lio=load_tape(fixed/'sensor/local.txt',True)
    # Match emitted LIO to exact tape, ignoring quaternion sign/normalization.
    for k in reports:
        t,x=load_tape(restore/k/'arm/run/lio_local.tum')
        assert len(t)==len(lio[0]) and np.max(np.abs(t-lio[0]))<=1 and np.max(np.abs(x[:,:3]-lio[1][:,:3]))<2e-8
        dq=Rotation.from_quat(x[:,3:]).inv()*Rotation.from_quat(lio[1][:,3:])
        assert np.max(dq.magnitude())<1e-6
    g=sorted(set(int(r['source_ns']) for r in read(fixed/'gnss.json')['rows']))
    ix=int(np.argmax(np.diff(g))); gap=(g[ix],g[ix+1])
    assert gap[1]-gap[0]==461400000000
    report=dict(stage='Map-1-C2-B4',source_run=52439289698,paired_mechanism_pass=True,
        absolute_reference='ETRS89 UTM32N surveyed base-center checkpoints; not continuous truth',
        reference_calibration=ref['map_validation'],T_utm_map=U.tolist(),T_map_lio=O.tolist(),T_map_world_common=W.tolist(),
        binding_max_element_delta=binding_diff,base_center_in_imu_m=lever.tolist(),query_pose_fit=False,gnss_runtime=False,
        gap_source_only_ns=list(gap),formal_accuracy_admission=False,live_frontend=False,promotion=False,arms={})
    for arm in ('LIO','H2','M025','M050'):
        t,v=lio if arm=='LIO' else load_tape(restore/arm/'arm/run/hf_local.tum')
        A=U@(O if arm=='LIO' else W); rows=[]
        for c in controls:
            q=ns(c['timestamp'])
            assert all(q>ns(str(reports[k]['first_map_submit_state_s'])) for k in ('M025','M050'))
            p,R,lo,hi=interp(t,v,q)
            pred=(A@np.r_[p+R.apply(lever),1])[:3]
            truth=np.array([float(c[k]) for k in ('easting','northing','height')])
            rows.append(dict(id=c['point_id'],env=c['env'],timestamp_ns=int(q),before_ns=lo,after_ns=hi,
                not_in_map_fit=c['point_id'] not in ref['map_fit_control_ids'],source_gnss_gap=gap[0]<q<gap[1],
                prediction_utm_m=pred.tolist(),residual_utm_m=(pred-truth).tolist()))
        groups={'all':rows,'indoor':[r for r in rows if r['env']=='indoor'],
          'transition':[r for r in rows if r['env']=='transition'],'outdoor':[r for r in rows if r['env']=='outdoor'],
          'not_in_map_fit':[r for r in rows if r['not_in_map_fit']], 'source_gnss_gap':[r for r in rows if r['source_gnss_gap']]}
        assert list(map(len,groups.values()))==[16,11,2,3,9,13]
        report['arms'][arm]=dict(samples=len(t),max_bracket_endpoint_ms=max(max(r['before_ns'],r['after_ns']) for r in rows)/1e6,
            groups={k:metric(v) for k,v in groups.items()},controls=rows)
    report['evaluation_integrity_pass']=True
    report['scope']='diagnostic absolute sparse-checkpoint accuracy; provisional covariances; no tuning/admission'
    receipt.write(out,report)

if __name__=='__main__':
    run(*(Path(s) for s in sys.argv[1:]))
