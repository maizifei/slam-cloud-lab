"""Read-only FPV2 historical native pose/clock contract and cross-map/GNSS
co-observation diagnostic. Do not derive HF factors or use any reference track."""
import json,math,sqlite3,sys
from pathlib import Path
from decimal import Decimal
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from rosbags.typesys import Stores,get_typestore
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt
def ns(x):return int(Decimal(str(x))*10**9)
def tum(p):
    r=[x.split() for x in p.read_text().splitlines() if x.strip() and not x.startswith('#')]
    t=np.array([ns(x[0]) for x in r],np.int64);v=np.array([x[1:] for x in r],float)
    assert np.all(np.diff(t)>0) and v.shape==(len(t),7) and np.isfinite(v).all()
    return t,v
def pose(v):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();T[:3,3]=v[:3];return T
def delta(A,B):return dict(position_m=float(np.linalg.norm(A[:3,3]-B[:3,3])),rotation_deg=float(Rotation.from_matrix(A[:3,:3].T@B[:3,:3]).magnitude()*180/np.pi))
def stats(v):
    if not len(v):return dict(n=0)
    x=np.array(v);return dict(n=len(x),rmse=float(np.sqrt(np.mean(x*x))),p50=float(np.median(x)),p95=float(np.percentile(x,95)),maximum=float(np.max(x)))
def stamp(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def near(t,h,limit):
    j=int(np.searchsorted(t,h));a=[i for i in [j-1,j] if 0<=i<len(t)]
    if not a:return None
    k=min(a,key=lambda i:abs(int(t[i])-h));return k if abs(int(t[k])-h)<=limit else None
def ecef(lla):
    la,lo=np.deg2rad(lla[:2]);h=lla[2];a=6378137.;e2=6.6943799901413165e-3;N=a/np.sqrt(1-e2*np.sin(la)**2)
    return np.array([(N+h)*np.cos(la)*np.cos(lo),(N+h)*np.cos(la)*np.sin(lo),(N*(1-e2)+h)*np.sin(la)])
def enu(lla,origin):
    la,lo=np.deg2rad(origin[:2]);R=np.array([[-np.sin(lo),np.cos(lo),0],[-np.sin(la)*np.cos(lo),-np.sin(la)*np.sin(lo),np.cos(la)],[np.cos(la)*np.cos(lo),np.cos(la)*np.sin(lo),np.sin(la)]])
    return R@(ecef(lla)-ecef(origin))
def go(c1,native,ca,nb,mp,out):
    out.mkdir(parents=True,exist_ok=True);q=dict(stage='input',formal_accuracy=False,reference_track_used=False,formal_map_to_enu_certified=False,emitted_HF_factors=0,promotion=False,gnss_shared_with_historical_HF=True)
    try:
        L=receipt.read(H/'INPUT_LOCK.json')
        for key,p in [('v2-c6-e1r2-ugv_transition00',native),('map5L-FPV2-campus-causal-probe',ca),('map5L-FPV2-north-causal-probe',nb),('map5M-FPV2-cross-map-geometry',mp)]:receipt.meta(L[key]);receipt.tree(L[key],p)
        lock=receipt.read(U/'map5h/LIO_LOCK.json');receipt.meta(lock);receipt.tree(lock,c1)
        a=c1/'f2a2/C1';te,ve=tum(native/'c6-replay/max_end/trajectory.tum');ts,vs=tum(native/'c6-replay/max_start/trajectory.tum');t,v=tum(a/'lio_local.tum')
        assert len(t)==len(te)==len(ts)==4911
        assert max(abs(t-te))<=5
        # The two historical time policies retain equal scan counts but can
        # assign different measurement timestamps; compare by scan index only.
        d0=[delta(pose(x),pose(y)) for x,y in zip(v,ve)];d1=[delta(pose(x),pose(y)) for x,y in zip(v,vs)]
        assert max(x['position_m'] for x in d0)<1e-5 and max(x['rotation_deg'] for x in d0)<1e-3,'C1 not exact historical max_end arm'
        p=native/'c6-replay/max_end/super_lio.yaml';d=yaml.safe_load(p.read_text())['/**']['ros__parameters'];assert d['lio.sensor.ouster_time_policy']=='max_end'
        E=np.eye(4);x=d['lio.extrinsic.lidar_imu'];E[:3,3]=x[:3];E[:3,:3]=np.reshape(x[3:],(3,3),order='F')
        plan=receipt.read(native/'c6-replay/plan.json');nq=receipt.read(native/'c6-replay/qualification.json')
        assert receipt.sha(p)==plan['configs']['max_end'] and nq['qualification_pass'] and not nq['header_origin_confirmed']
        assert receipt.read(c1/'c6-evidence/qualification.json')['source_lock']==receipt.read(native/'c6-evidence/qualification.json')['source_lock']
        q.update(stage='historical_native_contract',C1_source_max_end=True,C1_max_end_position_delta=stats([x['position_m'] for x in d0]),C1_max_start_scan_index_position_delta=stats([x['position_m'] for x in d1]),C1_max_start_scan_index_stamp_delta_ns=stats(abs(t-ts).tolist()),
            historical_extrinsic_matrix=E.tolist(),extrinsic_candidate=plan['candidate_extrinsic'],header_origin_confirmed=False,physical_time_policy_candidates=['max_end','max_start'],historical_time_policy='max_end')
        receipt.write(out/'report.json',q)
        store=get_typestore(Stores.ROS2_HUMBLE);dbpath=c1/'f2a2-bag/f2a2-bag_0.db3';db=sqlite3.connect(dbpath.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
        od=[];gn=[];frame={};origin=np.array(receipt.read(a/'enu_origin.json'))
        for topic,typ,rec,raw in db.execute("SELECT t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name IN ('/lio/odom','/rtk/fixed') ORDER BY m.timestamp,m.id"):
            msg=store.deserialize_cdr(raw,typ);h=stamp(msg)
            if topic=='/lio/odom':
                pos=msg.pose.pose.position;o=msg.pose.pose.orientation
                od.append((h,[pos.x,pos.y,pos.z,o.x,o.y,o.z,o.w]));frame.setdefault(topic,set()).add((msg.header.frame_id,msg.child_frame_id))
            else:
                pos=np.array([msg.latitude,msg.longitude,msg.altitude]);assert np.isfinite(pos).all()
                frame.setdefault(topic,set()).add(msg.header.frame_id);gn.append((h,enu(pos,origin),int(msg.status.status)))
        db.close();ot=np.array([x[0] for x in od],np.int64);ov=np.array([x[1] for x in od]);assert len(od)==4911 and len(gn)==209
        assert np.max(abs(ot-t))<=5 and np.max(np.linalg.norm(ov[:,:3]-v[:,:3],axis=1))<1e-5 and np.max((Rotation.from_quat(ov[:,3:]).inv()*Rotation.from_quat(v[:,3:])).magnitude())<1e-5
        # Archived heading matrix from C1 initialization only; never fit with
        # these held-out observations. Its interpretation remains a hypothesis.
        raw=(a/'heading_alignment.txt').read_text().splitlines();init=ns(raw[0].split()[0]);X=np.array([[float(x) for x in l.split()] for l in raw[1:5]])
        assert X.shape==(4,4) and np.allclose(X[-1],[0,0,0,1])
        cn=receipt.read(mp/'report.json');T=np.array(cn['T_campus_north_initial']);reports=[receipt.read(p/'report.json') for p in (ca,nb)]
        assert all(z['diagnostic_continuity_gate'] and not z['query_truth_read'] for z in reports)
        assert reports[0]['query_roster_sha256']==reports[1]['query_roster_sha256']
        B=[np.array(z['frozen_initial_binding']) for z in reports]
        rows=[{r['index']:r for r in receipt.read(p/'rows.json') if r['eligible_new'] and r.get('feedback',{}).get('accepted')} for p in (ca,nb)]
        common=sorted(set(rows[0])&set(rows[1]));assert len(common)==71
        gt=np.array([z[0] for z in gn],np.int64);assert np.all(np.diff(gt)>0);ht,hv=tum(a/'traj_online.txt')
        output=[];errs={x:[] for x in ('raw_lio_seed','campus_map','north_map','historical_HF')}
        for i in common:
            r,s=rows[0][i],rows[1][i];assert r['header_ns']==s['header_ns'] and r['lio_ns']==s['lio_ns']
            P,Q=[np.array(x['feedback']['output_map_sensor']) for x in (r,s)]
            h=r['header_ns'];j=near(t,r['lio_ns'],5);assert j is not None
            row=dict(index=i,source_ns=h,cross_map=delta(P,T@Q),after_last_GNSS=bool(h>gt[-1]))
            k=int(np.searchsorted(gt,h));u=near(ht,h,60_000_000)
            # GNSS gaps: interpolate only with two real bracketing fixes
            # within 650 ms, never extrapolate or call this independent truth.
            if 0<k<len(gt) and max(h-int(gt[k-1]),int(gt[k])-h)<=650_000_000 and u is not None and h>init+10*10**9:
                al=(h-int(gt[k-1]))/float(gt[k]-gt[k-1]);g=(1-al)*gn[k-1][1]+al*gn[k][1]
                p=[(X@pose(v[j]))[:3,3],(X@np.linalg.inv(B[0])@P)[:3,3],(X@np.linalg.inv(B[1])@Q)[:3,3],hv[u,:3]]
                row['gnss_bracket_ns']=[int(gt[k-1]),int(gt[k])];row['gnss_status']=[gn[k-1][2],gn[k][2]];row['gnss_consistency_m']={key:float(np.linalg.norm(y-g)) for key,y in zip(errs,p)}
                for key,val in row['gnss_consistency_m'].items():errs[key].append(val)
            output.append(row)
        receipt.write(out/'rows.json',output)
        q.update(stage='completed',archived_odometry_frames={k:[list(x) if isinstance(x,tuple) else x for x in sorted(z)] for k,z in frame.items()},cdr_tum_pose_equivalent_after_quaternion_normalization=True,cohort=len(common),
            cross_map_position=stats([r['cross_map']['position_m'] for r in output]),cross_map_rotation_deg=stats([r['cross_map']['rotation_deg'] for r in output]),gnss_coobservation={k:stats(x) for k,x in errs.items()},
            gnss_bracket_max_ns=650_000_000,gnss_first_ns=int(gt[0]),gnss_last_ns=int(gt[-1]),after_last_GNSS_new_scans=sum(x['after_last_GNSS'] for x in output),gnss_tail_s=float((t[-1]-gt[-1])/1e9),after_last_GNSS_cross_map_position=stats([x['cross_map']['position_m'] for x in output if x['after_last_GNSS']]),heading_init_ns=init,enu_origin_lla=origin.tolist(),T_enu_recorded_lio_hypothesis=X.tolist(),scope='GNSS consistency only, shared GNSS initialization, unqualified lever arm and raw sensor-vs-IMU hypothesis; no formal accuracy or production map factors')
    finally:receipt.write(out/'report.json',q);print(json.dumps(q,allow_nan=False),flush=True)
if __name__=='__main__':go(*map(Path,sys.argv[1:]))
