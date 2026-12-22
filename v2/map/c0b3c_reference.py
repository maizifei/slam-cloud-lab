"""Evaluator-only B3-C0: verify independent surveyed checkpoints and map calibration.
No GNSS, no query pose fit, no live algorithm or map factor tuning.
"""
import argparse,csv,decimal,hashlib,io,json,pathlib,zipfile
import numpy as np
from scipy.spatial.transform import Rotation
HERE=pathlib.Path(__file__).resolve().parent
def require(ok,msg):
    if not ok:raise ValueError(msg)
def sha(b):return hashlib.sha256(b).hexdigest()
def ns(v):return int(decimal.Decimal(v)*10**9)
def stats(e):
    return dict(n=len(e),rmse_m=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))),horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))),max_m=float(np.max(np.linalg.norm(e,axis=1))))
def ref(path,expected):
    b=path.read_bytes();require(sha(b)==expected,'official checkpoint SHA')
    rows=list(csv.DictReader(io.StringIO(b.decode())))
    require(len(rows)==16 and len({r['point_id'] for r in rows})==16,'control count')
    t=[ns(r['timestamp']) for r in rows]
    require(all(a<b for a,b in zip(t,t[1:])),'checkpoint timestamp order')
    require(all(r['env'] in ('outdoor','transition','indoor') for r in rows),'checkpoint environment')
    x=np.array([[float(r[k]) for k in ('easting','northing','height')] for r in rows]);require(np.isfinite(x).all(),'control coordinates')
    return rows,t,x
def main():
    p=argparse.ArgumentParser()
    for k in ('map-zip','local-zip','official','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();r=json.loads((HERE/'a2c0b3c-reference-request.json').read_text());a.out.parent.mkdir(parents=True,exist_ok=True)
    for f,k in ((a.map_zip,'map_artifact'),(a.local_zip,'local_artifact')):require(sha(f.read_bytes())==r[k]['sha256'],'artifact SHA')
    with zipfile.ZipFile(a.map_zip) as z:
        man=json.loads(z.read('map_manifest.json'));b=z.read('mapping_imu.tum')
        require(sha(z.read('map.pcd'))==r['map_sha256']==man['map_sha256'] and sha(b)==r['mapping_trajectory_sha256']==man['trajectory_sha256'],'map trajectory/point cloud identity')
        require(man['source_sequence']=='construction_seq1' and man['query_sequence_reserved']=='construction_seq2' and not man['uses_query_data'] and not man['uses_gnss_in_mapping'] and man['georeference']['status']=='local_unaligned','mapping independence')
    rr=[l.split() for l in b.decode().splitlines()];t=np.array([ns(x[0]) for x in rr],dtype=np.int64);poses=np.array([list(map(float,x[1:])) for x in rr])
    require(len(rr)==man['trajectory_count']==7272 and poses.shape==(7272,7) and np.isfinite(poses).all() and np.all(np.diff(t)>0) and np.max(abs(np.linalg.norm(poses[:,3:],axis=1)-1))<.002,'mapping poses')
    base=poses[:,:3]+Rotation.from_quat(poses[:,3:]).apply(r['base_center_in_imu_m'])
    with zipfile.ZipFile(a.local_zip) as z:lb=z.read('split-private/local.txt')
    require(sha(lb)==r['local_trajectory_sha256'],'query window identity')
    # Only use query timestamps for coverage; never parse position/orientation.
    qt=[int(l.split()[0]) for l in lb.decode().splitlines()];require(len(qt)==581 and all(x<y for x,y in zip(qt,qt[1:])),'query window count')
    p1,ts1,g1=ref(a.official/'ground_truth/construction_seq1.csv',r['seq1_csv_sha256'])
    p2,ts2,g2=ref(a.official/'ground_truth/construction_seq2.csv',r['seq2_csv_sha256'])
    ids=[x['point_id'] for x in p1];fit=np.arange(0,16,2);held=np.arange(1,16,2)
    require([ids[i] for i in fit]==r['map_fit_control_ids'] and [ids[i] for i in held]==r['map_validation_control_ids'],'predeclared split')
    v=[];dt=[]
    for ts in ts1:
        require(t[0]<=ts<=t[-1],'map control outside actual trajectory')
        i=int(np.argmin(abs(t-ts)));gap=abs(int(t[i])-ts);require(gap<=r['max_timestamp_association_ns'],'map control association');dt.append(gap);v.append(base[i])
    v=np.array(v);sc=v[fit].mean(0);dc=g1[fit].mean(0);vv=v[fit]-sc;gg=g1[fit]-dc
    U,S,Vt=np.linalg.svd(vv[:,:2].T@gg[:,:2]);require(S[-1]>1,'nondegenerate horizontal calibration')
    R=Vt.T@U.T
    if np.linalg.det(R)<0:Vt[-1]*=-1;R=Vt.T@U.T
    rot=np.eye(3);rot[:2,:2]=R;trans=dc-rot@sc;e=v@rot.T+trans-g1
    # Optional SE3 diagnostic, never choose it using query truth.
    U,S,Vt=np.linalg.svd(vv.T@gg);R3=Vt.T@U.T
    if np.linalg.det(R3)<0:Vt[-1]*=-1;R3=Vt.T@U.T
    e3=v@R3.T+(dc-R3@sc)-g1
    within=[i for i,ts in enumerate(ts2) if qt[0]<=ts<=qt[-1]]
    query_ids=[x['point_id'] for x in p2];eval_ids=[x for x in query_ids if x not in r['map_fit_control_ids']]
    # Coverage is not accuracy. Map-fit sites are separately reported on query.
    q=dict(experiment_id=r['experiment_id'],reference_inputs_verified=True,reference_scope=r['reference_scope'],official_revision=r['official_revision'],map_sha256=r['map_sha256'],mapping_trajectory_sha256=r['mapping_trajectory_sha256'],local_trajectory_sha256=r['local_trajectory_sha256'],seq1_csv_sha256=r['seq1_csv_sha256'],seq2_csv_sha256=r['seq2_csv_sha256'],map_fit_control_ids=r['map_fit_control_ids'],map_validation_control_ids=r['map_validation_control_ids'],map_association_max_ms=max(dt)/1e6,map_gravity_aligned_T_utm_map=np.vstack((np.column_stack((rot,trans)),[0,0,0,1])).tolist(),map_yaw_deg=float(np.degrees(np.arctan2(rot[1,0],rot[0,0]))),map_fit=stats(e[fit]),map_validation=stats(e[held]),map_se3_diagnostic_fit=stats(e3[fit]),map_se3_diagnostic_validation=stats(e3[held]),query_total_controls=len(p2),query_total_indoor_controls=sum(x['env']=='indoor' for x in p2),query_short_window_first_ns=str(qt[0]),query_short_window_last_ns=str(qt[-1]),query_short_window_control_ids=[query_ids[i] for i in within],query_short_window_indoor_controls=sum(p2[i]['env']=='indoor' for i in within),query_short_window_unseen_control_ids=[query_ids[i] for i in within if query_ids[i] in eval_ids],query_unseen_control_ids=eval_ids,query_first_indoor_offset_from_first_lio_s=(next(ts for ts,x in zip(ts2,p2) if x['env']=='indoor')-qt[0])/1e9,query_last_control_offset_from_first_lio_s=(ts2[-1]-qt[0])/1e9,reference_preflight_pass=True,requires_full_query_sequence=True,query_pose_evaluation=False,query_pose_fit=False,gnss_enabled=False,enu_registration_qualified=False,promotion=False)
    a.out.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(json.dumps(q),flush=True)
if __name__=='__main__':main()
