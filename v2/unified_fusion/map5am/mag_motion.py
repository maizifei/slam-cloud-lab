"""Map-5-I: actual historical frontend LIO -> sampled scan-end motion compensation
-> one bounded reference-assisted anchor -> fixed and past-match feedback shadows.
Not native deskew output, independent accuracy or HF admission.
"""
import math,json,sys,tempfile,sqlite3
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent;U=H.parent;OLD=U/'map5ij'
sys.path.insert(0,str(U/'map5h'))
import seeded_match as m
def load_lio(p):
    rows=[l.split() for l in p.read_text().splitlines()];t=np.array([int(r[0]) for r in rows],np.int64);v=np.array([r[1:] for r in rows],float)
    assert np.all(np.diff(t)>0) and np.isfinite(v).all();v[:,3:]/=np.linalg.norm(v[:,3:],axis=1)[:,None]
    return t,v
sys.path.insert(0,str(U/'map5p'))
from deskew import indexed,compensate
def motion(row,p,t,v,E,by,seen):
    assert m.receipt.sha(p)==row['sha256']
    d=np.load(p);xyz=d['xyz'];pt=int(row['header_ns'])+d['point_offset_ns'].astype(np.int64)
    k=by.get(int(row['header_ns']))
    if k is not None and abs(int(t[k])-int(row['scan_end_ns']))>60_000_000:return None,None,dict(reason='state_epoch_outside_scan_end_envelope')
    cloud,O,z=compensate(xyz,pt,k,t,v,E)
    if cloud is not None:
        z.update(scan_end_ns=int(row['scan_end_ns']),scan_end_minus_state_ns=int(row['scan_end_ns'])-z['state_ns'],
            ready_record_ns=max(int(row['record_ns']),seen[z['available_after_lio_state_ns']]),receipt_proxy_only=True)
    return cloud,O,z
def run(case,seq,mp,native,reference,out):
    out.mkdir(parents=True,exist_ok=True)
    q=dict(stage='input',case=case,sequence=seq,reference_assisted_anchor_only=True,formal_accuracy=False,online_runtime=False,native_deskew_output=False,interpolated_motion_compensation=True,emitted_HF_factors=0,promotion=False)
    try:
        lock=m.read(H/'INPUT_LOCK.json')['map5AJ-MAG4D-'+seq+'-native-LIO'];m.receipt.meta(lock);m.receipt.tree(lock,native)
        native=native/'native'
        a=m.read(native/'report.json');assert a['delivery_ordered_exact'] and a['stage']=='completed' and not a['reference_read'] and not a['prior_map_read'] and not a['GNSS_fused']
        assert m.receipt.sha(native/'lio-ns.txt')==a['lio_sha256'] and m.receipt.sha(native/'scan-roster.json')==a['scan_roster_sha256']
        lock=m.read(H/'INPUT_LOCK.json')['map5FR1-'+case+'-source-map'];m.receipt.meta(lock);m.receipt.tree(lock,mp)
        b=m.read(mp/'report.json');assert b['source_only_map'] and not b['uses_query_reference_for_map'] and seq not in b['source_geometry']['path'];q['source_map_path']=b['source_geometry']['path'];q['query_source_path']=a['source']['path'];q['source_session_name_distinct_not_independence_certification']=True;src=mp/b['map']['fine']['path'];assert m.receipt.sha(src)==b['map']['fine']['sha256']
        E=np.array(a['calibration']['T_imu_lidar']).reshape(4,4);origin=np.array(b['map']['origin_native_m'])
        t,v=load_lio(native/'lio-ns.txt');roster=m.read(native/'scan-roster.json')
        headers=[int(x) for x in (native/'r2r2-trace/published_lidar_ns.txt').read_text().splitlines()]
        by=indexed(headers,t,0,110_000_000)
        db=native/'measurements.sqlite3';assert m.receipt.sha(db)==a['measurement_cdr_tape_sha256']
        with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as d:
            actual=list(d.execute("SELECT header_ns,record_ns FROM measurements WHERE topic='/lio/odom' ORDER BY id"))
        assert [z[0] for z in actual]==t.tolist() and all(x[1]<=y[1] for x,y in zip(actual,actual[1:]));seen=dict(actual)
        summary=[];rows=[];anchor=None;A=None;Af=None
        with tempfile.TemporaryDirectory(prefix='map5i-shadow-') as tmp:
            tmp=Path(tmp)
            lock=m.read(H/'INPUT_LOCK.json')['map5AL-MAG4D-'+seq+'-paired-score'];m.receipt.meta(lock);m.receipt.tree(lock,reference)
            rf=reference/'official-reference.csv';rr=m.read(reference/'report.json')['reference_receipt'];assert m.receipt.sha(rf)==rr['sha256']
            rt,rv,schema=m.trajectory(rf,'mag_csv',out);tiles=m.Tiles(src,tmp)
            for i,r in enumerate(roster):
                cloud,O,assoc=motion(r,native/'scans'/r['file'],t,v,E,by,seen)
                row=dict(index=i,header_ns=r['header_ns'],association=assoc)
                if cloud is None:rows.append(row);continue
                ns=assoc['state_ns']
                if anchor is None and r['header_ns']-roster[0]['header_ns']<=60*10**9:
                    R,dt=m.ref_pose(rt,rv,ns,origin)
                    # Same prior H hypothesis: official reference pose is lidar.
                    # Convert to IMU using published factory transform.
                    z,X=m.trial(tiles,cloud,R@np.linalg.inv(E) if R is not None else None)
                    row['anchor_candidate']=z
                    if X is not None:
                        anchor=dict(i=i,state_ns=ns,source_header_ns=r['header_ns'],reference_bracket_max_ns=dt,T_map_imu=X.tolist())
                        Af=X@np.linalg.inv(O);A=Af.copy()
                elif anchor is not None:
                    for mode,B in [('fixed',Af),('feedback',A)]:
                        seed=B@O;z,X=m.trial(tiles,cloud,seed)
                        z['T_seed_map_imu']=seed.tolist();est=seed if X is None else X
                        z['T_output_map_imu']=est.tolist();row[mode]=z
                        if mode=='feedback' and X is not None:A=X@np.linalg.inv(O)
                    row['T_initial_anchor_LIO_map_imu']=(Af@O).tolist()
                rows.append(row)
                if i%20==0:print('causal scans',i+1,'anchor',anchor is not None,flush=True)
            # Reference evaluated only after runtime seeds and results fixed. Not independent truth.
            errors={k:[] for k in ('anchored_LIO','fixed_match','feedback_match')}
            for row in rows:
                if 'fixed' not in row:continue
                ref,_=m.ref_pose(rt,rv,row['association']['state_ns'],origin)
                if ref is None:continue
                for k,Z in [('anchored_LIO',row['T_initial_anchor_LIO_map_imu']),('fixed_match',row['fixed']['T_output_map_imu']),('feedback_match',row['feedback']['T_output_map_imu'])]:
                    errors[k].append(float(np.linalg.norm((np.array(Z)@E)[:3,3]-ref[:3,3])))
            def error(v):return dict(n=len(v),rms_m=float(np.sqrt(np.mean(np.square(v)))),p95_m=float(np.percentile(v,95))) if v else dict(n=0)
            for mode in ('fixed','feedback'):
                rr=[x[mode] for x in rows if mode in x];summary.append(dict(mode=mode,**m.stats(rr)))
            associated=[x['association'] for x in rows if x['association']['reason']=='associated']
            q.update(stage='completed',motion_policy='indexed LIO scan state, fully bracket all raw point times, delay readiness to latest dependent LIO callback',motion_dependency_delay_max_ms=max((x['additional_dependency_delay_ns']/1e6 for x in associated),default=None),all_point_extrapolation_zero=all(x['extrapolated_points']==0 for x in associated),native_lio_sha256=a['lio_sha256'],native_source_verified=True,roster=len(roster),motion_associated=sum(x['association']['reason']=='associated' for x in rows),
                association_reason_counts=dict(__import__('collections').Counter(x['association']['reason'] for x in rows)),anchor=anchor,anchor_window_s=60,causal_summary=summary,diagnostic_reference_errors={k:error(v) for k,v in errors.items()},
                reference_pose_frame_hypothesis='official pose is lidar at associated scan-end state, not certified',reference_used_only_for_anchor_and_posthoc_score=True,after_anchor_reference_not_used_for_seeds=True,source_map_sha256=m.receipt.sha(src),tiles=tiles.stats,negative_test=tiles.negative_test)
        m.write(out/'rows.json',rows)
    finally:
        m.write(out/'report.json',q);print(json.dumps({k:v for k,v in q.items() if k!='tiles'},allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
