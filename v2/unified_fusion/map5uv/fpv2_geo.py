"""Retrospective source-map-to-ENU diagnostic. Early scans localized using
frozen source-only binding, then GNSS fit on disjoint early/late epochs.
No reference trajectory, no joint factor admission or physical certification.
"""
import json,math,sqlite3,struct,sys,tempfile
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5p'))
import fpv2_motion as q
m=q.m;old=q.old
def ecef(lla):
    la,lo=np.deg2rad(lla[:2]);h=lla[2];a=6378137.;e2=6.6943799901413165e-3;N=a/np.sqrt(1-e2*np.sin(la)**2)
    return np.array([(N+h)*np.cos(la)*np.cos(lo),(N+h)*np.cos(la)*np.sin(lo),(N*(1-e2)+h)*np.sin(la)])
def enu(lla,origin):
    la,lo=np.deg2rad(origin[:2]);R=np.array([[-np.sin(lo),np.cos(lo),0],[-np.sin(la)*np.cos(lo),-np.sin(la)*np.sin(lo),np.cos(la)],[np.cos(la)*np.cos(lo),np.cos(la)*np.sin(lo),np.sin(la)]])
    return R@(ecef(lla)-ecef(origin))
def fix(b):
    assert b[:4]==b'\0\1\0\0';s,n=struct.unpack_from('<iI',b,4);l=struct.unpack_from('<I',b,12)[0];i=16+l
    status=struct.unpack_from('<b',b,i)[0];i=4+((i+1-4+1)//2*2)+2;i=4+((i-4+7)//8*8)
    v=struct.unpack_from('<12d',b,i)
    return s*10**9+n,status,np.array(v[:3]),np.array(v[3:]).reshape(3,3)
def fit(x,y,yaw=True):
    a=x-x.mean(0);b=y-y.mean(0);T=np.eye(4)
    if yaw:
        a=a[:,:2];b=b[:,:2];theta=math.atan2(float(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0])),float(np.sum(a*b)))
        R=Rotation.from_euler('z',theta).as_matrix()
    else:
        u,_,v=np.linalg.svd(a.T@b);D=np.eye(3);D[-1,-1]=np.linalg.det(v.T@u.T);R=v.T@D@u.T
    T[:3,:3]=R;T[:3,3]=y.mean(0)-R@x.mean(0);return T
def metric(x):
    x=np.array(x);return dict(n=len(x),rms_m=float(np.sqrt(np.mean(np.sum(x*x,axis=1)))),horizontal_rms_m=float(np.sqrt(np.mean(np.sum(x[:,:2]**2,axis=1)))),vertical_rms_m=float(np.sqrt(np.mean(x[:,2]**2))),p95_m=float(np.percentile(np.linalg.norm(x,axis=1),95)),bias_m=x.mean(0).tolist())
def run(scene,mp,timed,native,binding,c1,contract,out):
    out.mkdir(parents=True,exist_ok=True)
    L=m.read(U/'map5p/INPUT_LOCK.json');NL=m.read(U/'map5n/INPUT_LOCK.json')
    for a,k,p in [(L,'map5N-FPV2-native-timed-query',timed),(L,'map5O-FPV2-clock-frame-gnss-contract',contract),(NL,'v2-c6-e1r2-ugv_transition00',native)]:
        m.receipt.meta(a[k]);m.receipt.tree(a[k],p)
    a=m.read(U/'map5h/LIO_LOCK.json');m.receipt.meta(a);m.receipt.tree(a,c1)
    b,w,B,_,used=old.binding(scene,binding);fine,_=old.source(scene,mp)
    r=m.read(timed/'report.json');c=m.read(contract/'report.json')
    assert c['C1_source_max_end'] and r['raw_pcd_hash_equal_count']==99 and r['source_roster_sha256']==b['query_roster_sha256']
    roster=m.read(timed/'timed-roster.json');assert m.receipt.sha(timed/'timed-roster.json')==r['timed_roster_sha256']
    E=np.array(c['historical_extrinsic_matrix']);folder=native/'c6-replay/max_end';t,v=q.trow(folder/'trajectory.tum')
    headers=[int(s)*10**9+int(ns) for s,ns in (l.split() for l in (folder/'lidar.stamps').read_text().splitlines())];by=q.indexed(headers,t,-40_000_000,20_000_000)
    origin=np.array(c['enu_origin_lla']);db=c1/'f2a2-bag/f2a2-bag_0.db3'
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as sql:
        gn=[fix(b) for (b,) in sql.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/rtk/fixed' ORDER BY m.timestamp,m.id")]
    assert len(gn)==209 and all(x[0]<y[0] for x,y in zip(gn,gn[1:]))
    gt=np.array([x[0] for x in gn],np.int64);rows=[]
    with tempfile.TemporaryDirectory() as td:
        tiles=m.Tiles(fine,Path(td))
        for x in roster:
            idx=x['index'];h=x['header_ns']
            if h>gt[-1]:break
            scan=timed/'scans'/x['file'];assert m.receipt.sha(scan)==x['sha256'];d=np.load(scan)
            raw=d['raw_t_uint32'].astype(np.int64);cloud,O,z=q.compensate(d['xyz'],h+raw-x['t_max'],by.get(h),t,v,E)
            row=dict(index=idx,header_ns=h,association=z,cohort='train' if idx<=12 else 'heldout' if idx>=16 else 'excluded_binding_validation')
            if cloud is not None:
                match,T=m.trial(tiles,cloud,B@O);row['geometry']=match
                if T is not None:
                    ns=z['state_ns'];j=int(np.searchsorted(gt,ns))
                    if 0<j<len(gt) and max(ns-int(gt[j-1]),int(gt[j])-ns)<=650_000_000 and gn[j-1][1]>=0 and gn[j][1]>=0:
                        frac=(ns-int(gt[j-1]))/float(gt[j]-gt[j-1]);g=(1-frac)*enu(gn[j-1][2],origin)+frac*enu(gn[j][2],origin)
                        row.update(T_map_imu=T.tolist(),position_gnss_enu=g.tolist(),GNSS_brackets_ns=[int(gt[j-1]),int(gt[j])],GNSS_status=[gn[j-1][1],gn[j][1]],GNSS_covariance_diag=[np.diag(gn[k][3]).tolist() for k in (j-1,j)],zero_lever_arm_hypothesis=True)
            rows.append(row);print('early map match',idx,row.get('geometry',{}).get('reason'),flush=True)
    m.write(out/'rows.json',rows)
    tr=[r for r in rows if r['cohort']=='train' and 'position_gnss_enu' in r];va=[r for r in rows if r['cohort']=='heldout' and 'position_gnss_enu' in r]
    rep=dict(stage='completed',scene=scene,train_indices=[r['index'] for r in tr],heldout_indices=[r['index'] for r in va],reference_trajectory_used=False,retrospective_binding_not_online=True,physical_georeference_certified=False,emitted_HF_factors=0,promotion=False,GNSS_origin_lla=origin.tolist(),no_lever_arm_calibration=True)
    if len(tr)>=6 and len(va)>=4:
        assert max(r['GNSS_brackets_ns'][1] for r in tr)<min(r['GNSS_brackets_ns'][0] for r in va)
        x,y=(np.array([r[k] for r in tr]) for k in ('T_map_imu','position_gnss_enu'));x=x[:,:3,3]
        xx,yy=(np.array([r[k] for r in va]) for k in ('T_map_imu','position_gnss_enu'));xx=xx[:,:3,3]
        span=float(np.max(np.linalg.norm(x-x[0],axis=1)));rep['train_span_m']=span
        for key,yaw in [('yaw_only',True),('SE3_sensitivity',False)]:
            T=fit(x,y,yaw)
            train=metric(x@T[:3,:3].T+T[:3,3]-y);test=metric(xx@T[:3,:3].T+T[:3,3]-yy)
            rep[key]=dict(T_enu_map=T.tolist(),train=train,heldout=test)
        z=rep['yaw_only']['heldout'];rep['provisional_heldout_consistency_gate']=bool(span>=10 and z['horizontal_rms_m']<=.5 and z['p95_m']<=1.)
    else:rep.update(provisional_heldout_consistency_gate=False,reason='insufficient disjoint accepted coobservations')
    m.write(out/'report.json',rep);print(json.dumps(rep),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
