"""A2-C1: independent Seq1 map -> ellipsoidal ENU; causal measured C2 replay fixture.

Sidecar GNSS is the actual dataset receiver output, not bag-message replay.
Status and timestamps preserved. blt_std retained as metadata, not covariance.
No checkpoint/reference pose is read here or copied into the runtime fixture.
"""
import argparse,bisect,csv,decimal,hashlib,json,math,pathlib,types,zipfile
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from c0b3c2_prepare import get,prepare,sha,require,write
HERE=pathlib.Path(__file__).resolve().parent
def ns(s):return int(decimal.Decimal(s)*10**9)
def read(p):return json.loads(p.read_text())
def ecef(a):
    lat,lon,h=np.array(a,dtype=float).T;lat=np.deg2rad(lat);lon=np.deg2rad(lon);e2=(1/298.257223563)*(2-1/298.257223563);N=6378137./np.sqrt(1-e2*np.sin(lat)**2)
    return np.column_stack(((N+h)*np.cos(lat)*np.cos(lon),(N+h)*np.cos(lat)*np.sin(lon),((1-e2)*N+h)*np.sin(lat)))
def enu(a,origin):
    lat,lon=np.deg2rad(origin[:2])
    E=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
    return (ecef(a)-ecef(np.array([origin]))[0])@E.T
def sidecar(p,spec):
    b=p.read_bytes();require(sha(b)==spec['sha256'],'official sidecar hash')
    rows=[l.split() for l in b.decode().splitlines() if l and not l.startswith('#')]
    t=[ns(x[0]) for x in rows];v=np.array([list(map(float,x[1:])) for x in rows])
    require(v.shape==(spec['count'],5) and np.isfinite(v).all() and dict(zip(*np.unique(np.diff(t),return_counts=True)))=={int(k):v for k,v in spec["gap_counts"].items()},'sidecar exact 10Hz clock')
    require(int(np.sum(v[:,3]==4))==spec['fixed'] and np.all(v[:,3]==v[:,3].astype(int)),'fixed status count')
    return np.array(t,dtype=np.int64),v
def run_groups(t,v):
    idx=np.flatnonzero(v[:,3]==4);return np.split(idx,np.flatnonzero(np.diff(idx)>1)+1)
def errors(e):
    return dict(n=len(e),rmse_m=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))),xy_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),z_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))),max_m=float(np.max(np.linalg.norm(e,axis=1))),mean_m=e.mean(0).tolist())
def fit(a,b):
    ac=a.mean(0);bc=b.mean(0);U,S,V=np.linalg.svd((a-ac)[:,:2].T@(b-bc)[:,:2]);R=np.eye(3);R[:2,:2]=V.T@np.diag([1,np.linalg.det(V.T@U.T)])@U.T
    require(S[-1]>1,'degenerate horizontal registration')
    return R,bc-R@ac
def interp(t,p,tt):
    # Relative time avoids epoch precision in quaternion interpolation.
    k=np.searchsorted(t,tt);require(np.all(k>0) and np.all(k<len(t)),'interpolation exterior')
    require(np.all(tt-t[k-1]<=100000000) and np.all(t[k]-tt<=100000000),'association bracket')
    f=(tt-t[k-1])/(t[k]-t[k-1]);pos=(1-f[:,None])*p[k-1,:3]+f[:,None]*p[k,:3]
    return pos,Slerp((t-t[0])*1e-9,Rotation.from_quat(p[:,3:]))((tt-t[0])*1e-9)
def main(a):
    r=read(HERE/'a2c0c1-request.json');a.out.mkdir(parents=True,exist_ok=True);a.cache.mkdir(parents=True,exist_ok=True)
    geor=read(HERE/'a2c0b3c-reference-request.json')
    t1,v1=sidecar(a.official/'data/construction_seq1/rtk.txt',r['sidecar_seq1']);t2,v2=sidecar(a.official/'data/construction_seq2/rtk.txt',r['sidecar_seq2'])
    require(sha((a.official/'calib/calib.yaml').read_bytes())==r['calibration_sha256'],'official calibration identity')
    lever=np.array(r['antenna_in_imu_m']);origin=v1[0,:3].tolist()
    with zipfile.ZipFile(get(r['map_artifact'],a.cache)) as z:
        m=json.loads(z.read('map_manifest.json'));b=z.read('mapping_imu.tum')
        require(sha(b)==m['trajectory_sha256']==geor['mapping_trajectory_sha256'] and sha(z.read('map.pcd'))==m['map_sha256']==geor['map_sha256'] and m['source_sequence']=='construction_seq1' and not m['uses_query_data'] and not m['uses_gnss_in_mapping'],'exact mapping trajectory and map lock')
    rows=[l.split() for l in b.decode().splitlines()];tm=np.array([ns(x[0]) for x in rows]);p=np.array([list(map(float,x[1:])) for x in rows]);require(len(tm)==7272 and np.all(np.diff(tm)>0),'exact durable mapping pose sequence')
    groups=run_groups(t1,v1);require([len(g) for g in groups]==[1671,214],'mapping fixed windows')
    # Policy: first continuous fixed block for calibration; later block fully withheld.
    def pairs(g):
        g=g[(t1[g]>tm[0])&(t1[g]<tm[-1])];k=np.searchsorted(tm,t1[g]);g=g[(t1[g]-tm[k-1]<=100000000)&(tm[k]-t1[g]<=100000000)];pos,Q=interp(tm,p,t1[g])
        return g,pos+Q.apply(lever),enu(v1[g,:3],origin)
    fi,x,y=pairs(groups[0]);vi,xv,yv=pairs(groups[1]);R,T=fit(x,y);train=errors(x@R.T+T-y);held=errors(xv@R.T+T-yv)
    require(len(fi)>1000 and len(vi)>100 and train['rmse_m']<=r['max_mapping_fit_rmse_m'] and held['rmse_m']<=r['max_mapping_holdout_rmse_m'],'map ENU independent GNSS window qualification')
    geo=dict(map_id=m['map_id'],map_sha256=m['map_sha256'],source_sequence='construction_seq1',source_trajectory_sha256=sha(b),origin_lat_lon_ellipsoid_h=origin,T_enu_map=np.vstack((np.column_stack((R,T)),[0,0,0,1])).tolist(),yaw_deg=float(np.degrees(np.arctan2(R[1,0],R[0,0]))),fit=train,heldout_terminal=held,excluded_initial_fixed=len(groups[0])-len(fi),excluded_terminal_fixed=len(groups[1])-len(vi),fit_time_ns=[str(t1[fi[0]]),str(t1[fi[-1]])],heldout_time_ns=[str(t1[vi[0]]),str(t1[vi[-1]])],antenna_in_imu_m=lever.tolist(),gnss_height_datum='ellipsoidal; no geoid or UTM in graph',query_fit=False,checkpoint_fit=False,query_truth_read=False,qualified=True,promotion=False)
    write(a.out/'georef.json',geo)
    # Reacquire exact C1 immutable source, without PCD release or prior map on replay runner.
    prepare(types.SimpleNamespace(arm='map_off',cache=a.cache,root=a.work/'root',fixture=a.out/'sensor',out=a.work/'source-evidence'))
    s=read(a.out/'sensor/live-receipt.json');imu=[int(l.split()[0]) for l in (a.out/'sensor/imu.txt').read_text().splitlines()]
    local={int(l.split()[0]):list(map(float,l.split()[1:])) for l in (a.out/'sensor/local.txt').read_text().splitlines()}
    with zipfile.ZipFile(get(r['c2_map_on'],a.cache)) as z:
        readz=lambda n:json.loads(z.read(n))
        q=readz('live-runtime-qualification.json');require(z.read('live-runtime-qualification.json')==(HERE/'c0b3c2-map-on-result.json').read_bytes() and q['diagnostic_pass'] and readz('live-source-receipt.json')==s,'actual C2 clean qualification/source')
        events=[json.loads(l) for l in z.read('clean/live-events.jsonl').splitlines()];one=lambda key:next(e for e in events if e['type']==key)
        reg=one('registration');nreg=int(reg['source_ns']);approval=one('startup_receipt')['receipt'];require(nreg==int(q['registration_ns']) and approval==readz('clean/startup-approval.json') and approval['approved'],'C2 actual approval lock')
        records={int(e['source_ns']):e['record'] for e in events if e['type']=='matcher_result'}
        local_times=list(local);local_ticks=[imu[bisect.bisect_left(imu,n+50000000)] for n in local_times];imu_set=set(imu)
        dr=readz('clean/delivered.json');maps=[]
        for e in dr:
            n=int(e['source_ns']);d=int(e['delivery_ns']);rec=records[n]
            require(n>nreg and n in local and d in imu_set and 0<=d-n<=250000000 and rec['observation_valid'] and local_times[bisect.bisect_left(local_ticks,d)-1]==int(e['latest_lio_ns']),'qualified actual map dispatch')
            maps.append(dict(source_ns=str(n),delivery_ns=str(d),record=rec,latest_lio_ns=e['latest_lio_ns']))
        require(len(maps)==547 and all(int(x['delivery_ns'])<int(y['delivery_ns']) for x,y in zip(maps,maps[1:])),'C2 delivered sequence')
        write(a.out/'map-replay.json',dict(registration=reg,approval=approval,maps=maps,source='measured C2 real DDS dispatch, frozen not live matcher'))
    # Only retain fixed-status GNSS within source and registered graph window.
    # 50ms scheduled delay is explicit controlled transport, not measured GPS receiver latency.
    qgroups=run_groups(t2,v2);require([len(g) for g in qgroups]==[1121,261],'query fixed windows')
    g=[];counts=dict(nonfixed=int(np.sum(v2[:,3]!=4)),before_registration=0,tail=0,delivered=0)
    for t,v in zip(t2,v2):
        n=int(t)
        if int(v[3])!=4:continue
        if n<=nreg:counts['before_registration']+=1;continue
        k=bisect.bisect_left(imu,n+r['gnss_delivery_delay_ns'])
        if k==len(imu):counts['tail']+=1;continue
        require(0<=imu[k]-n-r['gnss_delivery_delay_ns']<=s['max_imu_tick_ns'],'first eligible GNSS tick')
        g.append(dict(source_ns=str(n),delivery_ns=str(imu[k]),frame='enu_ellipsoid',status=4,position_m=enu(v[None,:3],origin)[0].tolist(),lat_lon_h=v[:3].tolist(),blt_std_m=float(v[4])))
    counts['delivered']=len(g);require(sum(counts.values())==len(t2) and len(g)>1000,'exact GNSS accounting')
    write(a.out/'gnss.json',dict(rows=g,counts=counts,source_sha256=r['sidecar_seq2']['sha256'],delay_ns=r['gnss_delivery_delay_ns'],sigma_m=r['gnss_sigma_m'],height_datum='ellipsoid',fixed_gap_s=float((t2[qgroups[1][0]]-t2[qgroups[0][-1]])*1e-9),covariance_qualified=False))
    # Runtime artifact limited to these exact data files, no survey CSV or historical query trajectory.
    files=sorted(x for x in a.out.rglob('*') if x.is_file());write(a.out/'fixture-manifest.json',dict(files={str(f.relative_to(a.out)):sha(f.read_bytes()) for f in files},source_manifest_sha256=s['source_manifest_sha256'],map_count=len(maps),gnss_count=len(g),query_truth_read=False,promotion=False))
    print(json.dumps(dict(georef=geo,gnss=counts,fixed_gap_s=(t2[qgroups[1][0]]-t2[qgroups[0][-1]])*1e-9,map_count=len(maps)),allow_nan=False),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('cache','official','out','work'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();a.work.mkdir(parents=True,exist_ok=True);main(a)
