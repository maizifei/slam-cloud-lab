#!/usr/bin/env python3
"""C3-C: evaluator-only, six matched controls, independent surveyed checkpoints.

All transforms are frozen before Seq2 truth is opened: Seq1-only survey
registration, Seq1-only physical ENU registration, B1 reference-free LIO
bootstrap, B3 same-run map anchors, or G-native motion-heading result.
No ROS replay, no optimizer change, no query fit (including no scale or shift).
"""
import collections as C, json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
H=Path(__file__).resolve().parent;ROOT=H.parents[2]
sys.path.insert(0,str(H.parent/'map1c2b4'))
import eval as previous
receipt=previous.receipt;source=previous.source;read=previous.read;ns=previous.ns;load=previous.load_tape;interp=previous.interp
ARMS=('LIO','H','G-native','M050','G-anchor','J050')
HF=ARMS[1:]
BASE=np.array([-.073,-.023,-.172])
IMU='/livox/imu';LIO='/lio/odom';GNSS='/rtk/fixed';MAP='/map/prior_pose';ANCHOR='/map/prior_anchor'
def se3(M):
    A=np.array(M,float)
    assert A.shape==(4,4) and np.isfinite(A).all() and np.max(abs(A[3]-[0,0,0,1]))<1e-10
    assert np.max(abs(A[:3,:3].T@A[:3,:3]-np.eye(3)))<1e-9 and abs(np.linalg.det(A[:3,:3])-1)<1e-9
    return A
def ecef_rot(lla):
    a=6378137.;e2=6.6943799901413165e-3;lat,lon,h=lla;lat,lon=np.deg2rad([lat,lon])
    S,Cs=np.sin(lat),np.cos(lat);s,c=np.sin(lon),np.cos(lon);N=a/np.sqrt(1-e2*S*S)
    P=np.array([(N+h)*Cs*c,(N+h)*Cs*s,(N*(1-e2)+h)*S])
    R=np.array([[-s,c,0],[-S*c,-S*s,Cs],[Cs*c,Cs*s,S]])
    return P,R
def enu_change(o,target):
    x,r=ecef_rot(o);y,t=ecef_rot(target);T=np.eye(4);T[:3,:3]=t@r.T;T[:3,3]=t@(x-y);return se3(T)
def point(A,p,R,lever=BASE):return A[:3,:3]@(p+R.apply(lever))+A[:3,3]
def metric(rows):
    if not rows:return None
    v=np.array([r['residual_utm_m'] for r in rows]);xy=np.linalg.norm(v[:,:2],axis=1);z=abs(v[:,2]);xyz=np.linalg.norm(v,axis=1)
    a=previous.metric(rows)
    return dict(**a,horizontal_median_m=float(np.median(xy)),horizontal_max_m=float(xy.max()),vertical_abs_median_m=float(np.median(z)),
                vertical_abs_max_m=float(z.max()),xyz_p95_m=float(np.quantile(xyz,.95)))
def tape_assert_lio(o,ref):
    t,x=load(o);assert len(t)==len(ref[0]) and np.max(abs(t-ref[0]))<=1 and np.max(abs(x[:,:3]-ref[1][:,:3]))<2e-8
    dq=Rotation.from_quat(x[:,3:]).inv()*Rotation.from_quat(ref[1][:,3:]);assert dq.magnitude().max()<1e-6
def gauge(a,b,cuto):
    ta,va=a;tb,vb=b;mask=(ta>=tb[0])&(ta<=tb[-1])&(ta<cuto);tt=ta[mask]
    assert len(tt)>400
    x=va[mask];y=np.column_stack([np.interp(tt,tb,vb[:,k]) for k in range(3)])
    # Shift epoch before Slerp to avoid loss of sub-microsecond precision.
    off=int(tb[0]);r=Slerp((tb-off)*1e-9,Rotation.from_quat(vb[:,3:]))((tt-off)*1e-9)
    dist=np.linalg.norm(x[:,:3]-y,axis=1);angle=(Rotation.from_quat(x[:,3:]).inv()*r).magnitude()
    out=dict(n=int(len(tt)),position_rms_m=float(np.sqrt(np.mean(dist*dist))),position_max_m=float(dist.max()),rotation_max_rad=float(angle.max()))
    assert out['position_rms_m']<.005 and out['position_max_m']<.03 and out['rotation_max_rad']<.03,out
    return out
def validate_export(path,raw,T,global_path=None):
    t,x=load(path);rt,rv=raw
    # Native, joint, map-only output export is retained at exact HF timestamps.
    i=np.searchsorted(rt,t)
    assert np.all(i<len(rt)) and np.array_equal(rt[i],t)
    r=Rotation.from_quat(rv[i,3:]);z=(rv[i,:3]+r.apply(BASE))@T[:3,:3].T+T[:3,3]
    q=Rotation.from_matrix(T[:3,:3])*r
    em=float(np.max(np.linalg.norm(x[:,:3]-z,axis=1)));ea=float(np.max((Rotation.from_quat(x[:,3:]).inv()*q).magnitude()))
    assert em<1e-7 and ea<1e-7,(path,em,ea)
    if global_path is not None:
        gt,gv=load(global_path)
        assert np.array_equal(gt,t),(path,'true output/export timestamp disagreement')
    return dict(n=len(t),position_reproduction_max_m=em,orientation_reproduction_max_rad=ea)
def paired_groups(arms):
    groups=arms['J050']['groups']
    result={}
    for k in ('LIO','H','G-native','M050','G-anchor'):
        o={}
        for g in groups:
            a=groups[g];b=arms[k]['groups'][g]
            assert (a is None)==(b is None)
            if a is None:continue
            assert a['n']==b['n']
            v={}
            for m in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m'):
                v[m]=dict(baseline=b[m],joint=a[m],reduction_m=b[m]-a[m],reduction_percent=(b[m]-a[m])/b[m]*100. if b[m]>0 else None)
            o[g]=dict(n=a['n'],metrics=v)
        p=arms[k]['controls'];q=arms['J050']['controls'];assert [z['id'] for z in p]==[z['id'] for z in q]
        ds=[float(np.linalg.norm(x['residual_utm_m'])-np.linalg.norm(y['residual_utm_m'])) for x,y in zip(p,q)]
        result['J050__vs__'+k]=dict(groups=o,paired_xyz_difference_m={x['id']:d for x,d in zip(p,ds)},
            wins=sum(z>1e-6 for z in ds),ties=sum(abs(z)<=1e-6 for z in ds),losses=sum(z<-1e-6 for z in ds))
    return result
def run(restore,official,out):
    lock=read(H/'artifacts-lock.json')
    for k,v in lock.items():receipt.tree(v,restore/k)
    fixed=source.fetch('fixed',restore);pairfile=restore/'paired/paired-report.json';pair=read(pairfile)
    assert receipt.sha(pairfile)=='ed91414bede36672da6fe7d1c1b85a057ad047a4d58a5463a0f9efd6d654a0bf'
    brec=read(H/'B3_CI_RECEIPT.json');assert brec['passed'] and brec['report_sha256']==receipt.sha(pairfile) and brec['artifact_lock_sha256']==receipt.sha(H/'artifacts-lock.json')
    assert pair['passed'] and pair['all_same_topic_CDR_exact'] and pair['no_trajectory_alignment'] and pair['comparison_not_accuracy'] and not pair['query_truth_read'] and not pair['promotion']
    paths={k:restore/k/'arm' for k in HF};reports={k:read(paths[k]/'report.json') for k in HF}
    assert list(reports)==list(pair['reports']) and reports==pair['reports']
    plan=pair['plan'];assert plan==read(H.parent/'map1c3b3/LOCAL_PLAN.json')
    for k,v in reports.items():
        assert v['passed'] and v['no_query_truth'] and not v['formal_accuracy_admission'] and not v['promotion']
        s=v['summary'];assert s['lio_received']==5867 and s['lio_submitted']==5864
        buf=C.Counter(l.split('HF_DIAG_FACTOR,')[1].split(',')[0] for l in (paths[k]/'run/hf.log').open(errors='replace') if 'HF_DIAG_FACTOR,' in l)
        assert {n:buf[n] for n in v['factor_receipts']}==v['factor_receipts'] and sum(buf.values())==sum(v['factor_receipts'].values())
        assert s['gnss_submitted']=={'H':0,'G-native':1081,'M050':0,'G-anchor':1117,'J050':1117}[k]
        assert s.get('map_submitted',0)==(547 if k in ('M050','J050') else 0)
    for n in (IMU,LIO,GNSS,MAP,ANCHOR):assert len({v['fingerprints'][n]['sha256'] for v in reports.values() if n in v['fingerprints']})==1
    ref=read(ROOT/'v2/map/c0b3c-reference-result.json');req=read(ROOT/'v2/map/a2c0b3c-reference-request.json');b1=read(H.parent/'map1c2b/B1_CI_REPORT.json')
    physical=read(H.parent/'map1c3/C3_A_LOCAL_REPORT.json');geo=read(fixed/'georef.json')
    assert ref['reference_inputs_verified'] and ref['reference_preflight_pass'] and not ref['query_pose_fit']
    assert ref['map_sha256']==b1['map_sha256']==geo['map_sha256']==source.LOCK['map_sha256']
    assert ref['official_revision']==source.LOCK['official']['revision'] and req['official_revision']==ref['official_revision']
    assert set(ref['map_fit_control_ids']).isdisjoint(ref['map_validation_control_ids'])
    assert b1['reference_free_geometry_gate_pass'] and not b1['query_truth_read']
    assert physical['source_preflight_pass'] and not physical['query_truth_read'] and not physical['checkpoint_fit']
    for i in (1,2):
        assert ref[f'seq{i}_csv_sha256']==req[f'seq{i}_csv_sha256']==source.LOCK['official']['sha256'][f'construction_seq{i}']
    assert np.array_equal(np.array(req['base_center_in_imu_m']),BASE)
    U=se3(ref['map_gravity_aligned_T_utm_map']);O=se3(b1['T_map_recorded_lio']);E=se3(geo['T_enu_map'])
    assert np.max(abs(E-np.array(physical['physical_registration']['T_enu_map'])))<1e-10
    fixed_origin=geo['origin_lat_lon_ellipsoid_h'];assert fixed_origin==physical['physical_registration']['origin_lat_lon_ellipsoid_h']
    # This is a local rigid survey bridge for this map, not a global UTM/height-datum converter.
    B=se3(U@np.linalg.inv(E));W=se3(reports['M050']['T_map_world'])
    bind_delta={k:float(np.max(abs(W-se3(reports[k]['T_map_world'])))) for k in ('M050','G-anchor','J050')};assert max(bind_delta.values())<1e-5
    mats={'LIO':U@O,'H':U@W,'M050':U@W}
    for k in ('G-anchor','J050'):
        T=se3(reports[k]['T_fixed_enu_world']);A=se3(reports[k]['T_map_world'])
        assert np.max(abs(T-E@A))<1e-9
        assert np.max(abs(B@T-U@A))<1e-8
        mats[k]=U@A
    gn=reports['G-native'];d=paths['G-native']/'run';lines=(d/'heading_alignment.txt').read_text().splitlines()
    T=se3([list(map(float,z.split())) for z in lines[1:]])
    native_origin=read(d/'enu_origin.json');assert native_origin==gn['native_enu_origin']
    assert np.max(abs(T-se3(gn['native_T_enu_world'])))<1e-10
    C_enu=enu_change(native_origin,fixed_origin);native_fixed=se3(C_enu@T)
    assert np.max(abs(native_fixed-se3(gn['T_fixed_enu_world'])))<1e-8
    mats['G-native']=B@native_fixed
    for k in mats:mats[k]=se3(mats[k])
    source.ck(fixed/'sensor/local.txt',source.LOCK['local_sha256'])
    tapes={'LIO':load(fixed/'sensor/local.txt',True)}
    for k in HF:
        tapes[k]=load(paths[k]/'run/hf_local.tum');tape_assert_lio(paths[k]/'run/lio_local.tum',tapes['LIO'])
    tape_assert_lio(paths['H']/'LIO_source.tum',tapes['LIO'])
    gcheck={k:gauge(tapes[k],tapes['H'],plan['approval_ns']-20_000_000) for k in HF if k!='H'}
    exports={};global_tapes={}
    for k in ('G-native','M050','G-anchor','J050'):
        T=se3(reports[k]['T_fixed_enu_world'])
        exports[k]=validate_export(paths[k]/'fixed_enu_base.tum',tapes[k],T,None if k=='M050' else paths[k]/'run/traj_online.txt')
        global_tapes[k]=load(paths[k]/'fixed_enu_base.tum')
    # No Seq2 controls have been opened before this point. Evaluation uses
    # exactly the locked Seq1-only transform, no recomputation or query fit.
    source.controls('construction_seq1',official);controls=source.controls('construction_seq2',official)
    assert len(controls)==16 and len({c['point_id'] for c in controls})==16
    g=plan['largest_fixed_gap'];gap=(g['previous_source_ns'],g['source_ns']);assert gap[1]-gap[0]==461400000000
    official_g=sorted(set(int(r['source_ns']) for r in read(fixed/'gnss.json')['rows']));ix=int(np.argmax(np.diff(official_g)));assert gap==(official_g[ix],official_g[ix+1])
    result=dict(stage='Map-1-C3-C',source_run=52466208227,paired_mechanism_pass=True,archive_tree_lock=True,b3_pair_sha256=receipt.sha(pairfile),
        absolute_reference=ref['reference_scope'],official_revision=ref['official_revision'],reference_calibration=ref['map_validation'],
        survey_fit_controls=ref['map_fit_control_ids'],survey_validation_controls=ref['map_validation_control_ids'],
        T_utm_map=U.tolist(),T_fixed_enu_map=E.tolist(),T_utm_fixed_enu_local_bridge=B.tolist(),T_map_recorded_lio=O.tolist(),T_map_world_common=W.tolist(),
        native_first_fix_origin=native_origin,T_fixed_enu_native_enu=C_enu.tolist(),T_eval_utm_by_input_frame={k:mats[k].tolist() for k in ARMS},
        binding_max_element_delta=bind_delta,pre_anchor_same_raw_world_gauge=gcheck,actual_base_export_reproduction=exports,base_center_in_imu_m=BASE.tolist(),
        gap_source_only_ns=list(gap),query_pose_fit=False,query_truth_evaluator_only=True,continuous_truth=False,formal_accuracy_admission=False,
        live_frontend=False,calibrated_covariance=False,promotion=False,arms={})
    for arm in ARMS:
        t,v=tapes[arm];A=mats[arm];rows=[];xcheck=[]
        for c in controls:
            q=ns(c['timestamp']);assert q>plan['approval_ns']
            if arm in global_tapes:
                gt,gv=global_tapes[arm];assert gt[0]<=q<=gt[-1]
            pos,rot,lo,hi=interp(t,v,q);pred=point(A,pos,rot)
            truth=np.array([float(c[k]) for k in ('easting','northing','height')])
            if arm in global_tapes:
                pp,rr,_,_=interp(gt,gv,q)
                # Exported base interpolation is a separate approximation to
                # raw pose SLERP + base lever; quantify rather than fit.
                pred2=B[:3,:3]@pp+B[:3,3];delta=float(np.linalg.norm(pred-pred2));assert delta<.003,(arm,c['point_id'],delta)
                xcheck.append(delta)
            segment='pre_gap' if q<=gap[0] else ('gap' if q<gap[1] else 'post_gap')
            rows.append(dict(id=c['point_id'],env=c['env'],timestamp_ns=int(q),before_ns=lo,after_ns=hi,segment=segment,
                not_in_map_fit=c['point_id'] not in ref['map_fit_control_ids'],source_gnss_gap=segment=='gap',
                truth_utm_m=truth.tolist(),prediction_utm_m=pred.tolist(),residual_utm_m=(pred-truth).tolist(),xyz_m=float(np.linalg.norm(pred-truth)),
                signed_z_m=float(pred[2]-truth[2])))
        groups={'all':rows,'indoor':[r for r in rows if r['env']=='indoor'],'transition':[r for r in rows if r['env']=='transition'],
                'outdoor':[r for r in rows if r['env']=='outdoor'],'not_in_map_fit':[r for r in rows if r['not_in_map_fit']],
                'source_gnss_gap':[r for r in rows if r['source_gnss_gap']],'pre_gap':[r for r in rows if r['segment']=='pre_gap'],
                'post_gap':[r for r in rows if r['segment']=='post_gap'],'post_gap_first_5s':[r for r in rows if gap[1]<=r['timestamp_ns']<gap[1]+5_000_000_000]}
        assert list(map(len,groups.values()))==[16,11,2,3,9,13,2,1,0]
        result['arms'][arm]=dict(samples=len(t),max_bracket_endpoint_ms=max(max(r['before_ns'],r['after_ns']) for r in rows)/1e6,
            fixed_base_export_checkpoint_delta_max_m=max(xcheck) if xcheck else None,groups={k:metric(v) for k,v in groups.items()},controls=rows)
    result['paired_joint_vs_controls']=paired_groups(result['arms'])
    # Pure LIO numerical continuity with previous B4 evaluator; H/M rerun
    # statistics are diagnostics, not a fit or selection mechanism.
    old=read(H.parent/'map1c2b4/B4_LOCAL_REPORT.json')
    result['prior_b4_regression']={}
    for k,b4 in [('LIO','LIO'),('H','H2'),('M050','M050')]:
        now=result['arms'][k]['groups']['all'];was=old['arms'][b4]['groups']['all']
        delta={m:now[m]-was[m] for m in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')}
        if k=='LIO':assert max(abs(x) for x in delta.values())<1e-9
        result['prior_b4_regression'][k]=delta
    result['postgap_checkpoint_offset_s']=[(r['timestamp_ns']-gap[1])/1e9 for r in result['arms']['J050']['controls'] if r['segment']=='post_gap']
    result['recovery_continuity_not_accuracy']={k:reports[k]['postgap_first_5s_step_m'] for k in HF}
    result['scope']='diagnostic sparse surveyed base-center precision; fixed local bridge, no fitted query alignment; provisional factors and real archived map measurements; no production admission'
    result['evaluation_integrity_pass']=True
    receipt.write(out,result)
    for k,v in result['arms'].items():
        print(k,'all',v['groups']['all'],'gap',v['groups']['source_gnss_gap'],flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
