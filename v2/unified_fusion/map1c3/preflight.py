#!/usr/bin/env python3
"""C3-A: reproduce physical map->ENU from mapping run, verify GNSS source and
causal joint-frame contract. No query truth, runtime replay, graph mutation or
production admission. Only Mapping Seq1 is fitted; Seq2 GNSS is audited."""
import bisect, hashlib, json, sys, zipfile
from decimal import Decimal
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

H=Path(__file__).resolve().parent
R=H.parents[2]
sys.path.insert(0,str(H.parent/'map0'))
import audit_construction as source

def read(p): return json.loads(p.read_text())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def ck(p,h): assert sha(p)==h, str(p)
def ns(s): return int(Decimal(s)*10**9)

def ecef(a):
    lat,lon,h=np.asarray(a,dtype=float).T
    lat,lon=np.deg2rad(lat),np.deg2rad(lon)
    e2=6.6943799901413165e-3
    n=6378137./np.sqrt(1-e2*np.sin(lat)**2)
    return np.column_stack(((n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),((1-e2)*n+h)*np.sin(lat)))

def enu(a,origin):
    lat,lon=np.deg2rad(origin[:2])
    E=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
    return (ecef(a)-ecef([origin])[0])@E.T

def sidecar(p,spec):
    ck(p,spec['sha256'])
    rows=[x.split() for x in p.read_text().splitlines() if x.strip() and not x.startswith('#')]
    t=np.array([ns(x[0]) for x in rows],dtype=np.int64)
    v=np.array([list(map(float,x[1:])) for x in rows])
    assert v.shape==(spec['count'],5) and np.isfinite(v).all()
    assert dict(zip(*np.unique(np.diff(t),return_counts=True)))=={int(k):v for k,v in spec['gap_counts'].items()}
    assert np.sum(v[:,3]==4)==spec['fixed'] and np.all(v[:,3]==v[:,3].astype(int))
    return t,v

def groups(v):
    ix=np.flatnonzero(v[:,3]==4)
    return np.split(ix,np.flatnonzero(np.diff(ix)>1)+1)

def errors(e):
    return dict(n=len(e),rmse_m=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))),xy_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),z_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))),max_m=float(np.max(np.linalg.norm(e,axis=1))),mean_m=e.mean(0).tolist())

def pose_check(T):
    assert T.shape==(4,4) and np.isfinite(T).all() and np.max(np.abs(T[3]-[0,0,0,1]))<1e-12
    assert np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),rtol=0,atol=1e-8) and np.linalg.det(T[:3,:3])>0.99999999

def apply(T,v): return np.asarray(v)@T[:3,:3].T+T[:3,3]

def near(a,b,tol=1e-7):
    assert np.allclose(a,b,rtol=0,atol=tol),(a,b)

def map_registration(archive,req,t,v,origin,antenna,geo):
    ck(archive,req['map_artifact']['sha256'])
    with zipfile.ZipFile(archive) as z:
        m=json.loads(z.read('map_manifest.json'));b=z.read('mapping_imu.tum')
        assert hashlib.sha256(z.read('map.pcd')).hexdigest()==m['map_sha256']==source.LOCK['map_sha256']
        assert hashlib.sha256(b).hexdigest()==m['trajectory_sha256']==source.LOCK['mapping_trajectory_sha256']
        assert m['source_sequence']=='construction_seq1' and m['pose_child_frame']=='imu'
        assert not m['uses_gnss_in_mapping'] and not m['uses_query_data']
    rows=[x.split() for x in b.decode().splitlines()]
    tm=np.array([ns(x[0]) for x in rows],dtype=np.int64)
    p=np.array([list(map(float,x[1:])) for x in rows])
    assert len(tm)==7272 and np.all(np.diff(tm)>0)
    def match(ix):
        ix=ix[(t[ix]>tm[0])&(t[ix]<tm[-1])]
        k=np.searchsorted(tm,t[ix]);ix=ix[(t[ix]-tm[k-1]<=100000000)&(tm[k]-t[ix]<=100000000)]
        k=np.searchsorted(tm,t[ix]); f=(t[ix]-tm[k-1])/(tm[k]-tm[k-1])
        pos=(1-f[:,None])*p[k-1,:3]+f[:,None]*p[k,:3]
        Q=Slerp((tm-tm[0])*1e-9,Rotation.from_quat(p[:,3:]))((t[ix]-tm[0])*1e-9)
        return ix,pos+Q.apply(antenna),enu(v[ix,:3],origin)
    g=groups(v);assert [len(x) for x in g]==[1671,214]
    i,x,y=match(g[0]);j,xv,yv=match(g[1])
    assert len(i)==1599 and len(j)==203 and t[i[-1]]<t[j[0]]
    ac=x.mean(0);bc=y.mean(0);U,S,V=np.linalg.svd((x-ac)[:,:2].T@(y-bc)[:,:2]);assert S[-1]>1
    A=np.eye(4);A[:2,:2]=V.T@np.diag([1,np.linalg.det(V.T@U.T)])@U.T;A[:3,3]=bc-A[:3,:3]@ac
    pose_check(A)
    fit,held=errors(apply(A,x)-y),errors(apply(A,xv)-yv)
    assert fit['rmse_m']<=req['max_mapping_fit_rmse_m'] and held['rmse_m']<=req['max_mapping_holdout_rmse_m']
    near(A,geo['T_enu_map'])
    for key,computed in [('fit',fit),('heldout_terminal',held)]:
        for k,val in computed.items():near(val,geo[key][k])
    assert [str(t[i[0]]),str(t[i[-1]])]==geo['fit_time_ns'] and [str(t[j[0]]),str(t[j[-1]])]==geo['heldout_time_ns']
    return A,fit,held

def covariance_in_world(EW,sigma):
    Q=EW[:3,:3]
    C=Q.T@np.diag(np.square(sigma))@Q
    # Diagonal-only factor API: majorize discarded correlation (D-C PSD).
    d=np.diag(C)+np.sum(np.abs(C-np.diag(np.diag(C))),axis=1)
    assert np.min(np.linalg.eigvalsh(np.diag(d)-C))>=-1e-12
    assert np.min(d)>0
    return C,np.sqrt(d)

def frame_contract_selftest(A,antenna,sigma):
    # Synthetic non-commuting full-SE(3) world and map poses, including tilt.
    # Exercise transform direction, one lever arm, covariance and wrong-order failure.
    W=np.eye(4);W[:3,:3]=Rotation.from_euler('xyz',[.12,-.09,.71]).as_matrix();W[:3,3]=[2,-3,.4]
    P=np.eye(4);P[:3,:3]=Rotation.from_euler('xyz',[-.21,.08,.4]).as_matrix();P[:3,3]=[7,2,-1]
    EW=A@W;pose_check(EW)
    z=apply(EW,apply(P,antenna));v=apply(np.linalg.inv(EW),z)
    near(v,apply(P,antenna),1e-10)
    assert np.linalg.norm(apply(np.linalg.inv(W@A),z)-v)>.1
    assert np.linalg.norm(v-P[:3,3])>.05
    assert np.linalg.norm(apply(P,2*antenna)-v)>.05
    C,s=covariance_in_world(EW,sigma)
    assert np.max(np.abs(C-np.diag(np.diag(C))))>1e-4
    # An isotropic sigma must remain unchanged regardless of attitude.
    _,s0=covariance_in_world(EW,[.2]*3);near(s0,[.2]*3,1e-10)
    return dict(composition_direction=True,lever_once=True,covariance_majorizer_psd=True,isotropic_invariant=True,
                synthetic_noncommuting_transforms=True)

def run(restore,archive,official,out):
    fixed=source.fetch('fixed',restore)
    manifest=read(fixed/'fixture-manifest.json')
    assert not manifest['query_truth_read'] and not manifest['promotion']
    assert manifest['map_count']==547 and manifest['gnss_count']==1124
    for p,h in manifest['files'].items():ck(fixed/p,h)
    req=read(R/'v2/map/a2c0c1-request.json')
    geo=read(fixed/'georef.json')
    assert geo==read(R/'v2/map/c0c1-georef-ci-result.json')
    assert geo['qualified'] and not geo['query_fit'] and not geo['checkpoint_fit'] and not geo['query_truth_read']
    assert geo['gnss_height_datum']=='ellipsoidal; no geoid or UTM in graph'
    assert geo['source_sequence']=='construction_seq1'
    p=official/'calib/calib.yaml';ck(p,req['calibration_sha256'])
    off=yaml.safe_load(p.read_text())['reference_offsets']
    antenna=np.array(off['gnss_antenna_phase_center']);base=np.array(off['base_center'])
    near(antenna,req['antenna_in_imu_m']);near(antenna,geo['antenna_in_imu_m'])
    assert not np.array_equal(antenna,base)
    t1,v1=sidecar(official/'data/construction_seq1/rtk.txt',req['sidecar_seq1'])
    origin=v1[0,:3];near(origin,geo['origin_lat_lon_ellipsoid_h'])
    EM,fit,held=map_registration(archive,req,t1,v1,origin,antenna,geo)
    t2,v2=sidecar(official/'data/construction_seq2/rtk.txt',req['sidecar_seq2'])
    g=groups(v2);assert [len(x) for x in g]==[1121,261]
    boot=read(H.parent/'map1c2b/M_SOURCE_PREFLIGHT.json');approval=boot['registration_delivery_ns']
    assert t1[-1]<t2[0] and int(geo['heldout_time_ns'][1])<int(t2[0])
    assert boot['map_sha256']==geo['map_sha256'] and boot['b1_validation_complete_before_approval']
    tape=read(fixed/'gnss.json');sigma=tape['sigma_m'];assert sigma==req['gnss_sigma_m'] and not tape['covariance_qualified']
    assert tape['height_datum']=='ellipsoid' and tape['source_sha256']==req['sidecar_seq2']['sha256'] and tape['delay_ns']==req['gnss_delivery_delay_ns']==50000000
    imu=[int(l.split()[0]) for l in (fixed/'sensor/imu.txt').read_text().splitlines()]
    assert len(imu)==119819 and min(np.diff(imu))>0
    max_tick=int(max(np.diff(imu)))
    count=dict(nonfixed=0,before_registration=0,tail=0,delivered=0);computed=[]
    for n,v in zip(t2,v2):
        if v[3]!=4:count['nonfixed']+=1;continue
        n=int(n)
        if n<=approval:count['before_registration']+=1;continue
        k=bisect.bisect_left(imu,n+tape['delay_ns'])
        if k==len(imu):count['tail']+=1;continue
        assert 0<=imu[k]-n-tape['delay_ns']<=max_tick
        computed.append((n,imu[k],v));count['delivered']+=1
    assert count==tape['counts']==dict(nonfixed=4611,before_registration=254,tail=4,delivered=1124)
    assert sum(count.values())==len(t2)
    xyz=enu([v[:3] for n,d,v in computed],origin)
    actual=tape['rows'];assert len(actual)==len(computed)
    for k,(n,d,v) in enumerate(computed):
        a=actual[k];assert a['source_ns']==str(n) and a['delivery_ns']==str(d) and a['frame']=='enu_ellipsoid' and a['status']==4
        assert a['lat_lon_h']==v[:3].tolist() and a['blt_std_m']==v[4]
        near(a['position_m'],xyz[k],1e-7)
    stamps=np.array([n for n,d,v in computed]);deliv=np.array([d for n,d,v in computed])
    assert np.all(np.diff(stamps)>0) and np.all(np.diff(deliv)>0)
    ix=int(np.argmax(np.diff(stamps)));gap=int(stamps[ix+1]-stamps[ix]);assert gap==461400000000
    delays=(deliv-stamps)/1e6
    # 80 ms scheduling delay is inherited from H2/M replay. A terminal fix
    # may be received yet have insufficient real IMU to satisfy the delay.
    tail=stamps[stamps+80000000>imu[-1]]
    assert len(tail)==1 and int(tail[0])==int(stamps[-1])
    # B3 receipt is diagnostic only (actual replay must derive its own binding).
    b3=read(H.parent/'map1c2b4/B3_M_R1_CI_RECEIPT.json')
    W=np.array(b3['arm_reports']['M050']['T_map_world']);pose_check(W)
    EW=EM@W;pose_check(EW);C,diag=covariance_in_world(EW,sigma)
    map_source=read(fixed/'map-replay.json');dmap=int(map_source['maps'][0]['delivery_ns'])
    report=dict(stage='Map-1-C3-A',source_preflight_pass=True,query_truth_read=False,query_fit=False,
      checkpoint_fit=False,promotion=False,production_admission=False,actual_graph_verified=False,
      physical_registration=dict(source='Construction Seq1 only',map_sha256=geo['map_sha256'],origin_lat_lon_ellipsoid_h=origin.tolist(),
        T_enu_map=EM.tolist(),fit=fit,heldout_terminal=held,fit_ids_disjoint=True,height_datum='ellipsoidal',map_archive_sha256=req['map_artifact']['sha256']),
      calibration=dict(antenna_in_imu_m=antenna.tolist(),base_center_in_imu_m=base.tolist(),calib_sha256=req['calibration_sha256']),
      gnss=dict(accounting=count,raw_fixed_count=int(np.sum(v2[:,3]==4)),raw_sidecar_count=len(t2),fix_windows=[len(x) for x in g],
        source_gap_s=gap/1e9,source_gap_ns=[int(stamps[ix]),int(stamps[ix+1])],retained_windows=[ix+1,len(stamps)-ix-1],
        first_source_ns=int(stamps[0]),last_source_ns=int(stamps[-1]),first_delivery_ns=int(deliv[0]),last_delivery_ns=int(deliv[-1]),
        controlled_delay_ms=dict(min=float(min(delays)),p95=float(np.quantile(delays,.95)),max=float(max(delays))),
        first_fix_source_after_approval_ms=(int(stamps[0])-approval)/1e6,first_fix_delivery_after_approval_ms=(int(deliv[0])-approval)/1e6,
        first_map_delivery_after_approval_ms=(dmap-approval)/1e6,
        inherited_factor_delay_s=.08,last_real_imu_ns=imu[-1],terminal_ineligible_ns=[int(x) for x in tail],
        max_potential_factors_after_delay=len(stamps)-len(tail),provisional_sigma_enu_m=sigma,receiver_covariance_qualified=False,
        controlled_transport_not_measured_latency=True,all_retained_rows_reproduced=True),
      joint_frame=dict(binding_owner='same-run map bootstrap, once; never legacy motion re-anchor',compose='T_E_W=T_E_M*T_M_W; z_W=inverse(T_E_W)*z_E; HF applies antenna lever once',
        no_runtime_historical_world_transform=True,illustrative_B3_M050_T_enu_world=EW.tolist(),
        illustrative_B3_covariance_world_m2=C.tolist(),candidate_conservative_diagonal_sigma_m=diag.tolist(),
        covariance_rule='Dii=Cii+sum(abs(Cij),j!=i); D-C positive semidefinite',prebind_fix_policy='queue until bound within delay/lag; reject explicitly if stale; never restamp',
        first_fix_delivery_precedes_anchor_worst_allowed_deadline=bool(deliv[0]<approval+500000000),selftest=frame_contract_selftest(EM,antenna,sigma)),
      runtime_gate='C3-B must prove one-time same-run binding, exact decoded CDR, no silent terminal drop, explicit joint opt-in; GNSS and map factor witnesses')
    source.write(out,report)

if __name__=='__main__':run(*(Path(s) for s in sys.argv[1:]))
