"""Map-free, causal GNSS motion alignment; separate optional frozen map factors."""
import argparse,bisect,json,math,pathlib,shutil,zipfile
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from c0b3c2_prepare import get,sha,require,write
from c0c1_prepare import ecef,enu,sidecar,run_groups,errors
HERE=pathlib.Path(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
def request():return read(HERE/'p08-request.json')
def posevec(T):return np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_quat()].tolist()
def mat(p):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(p[3:]).as_matrix();T[:3,3]=p[:3];return T
def frame(origin):
    lat,lon=np.deg2rad(origin[:2]);return np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
def fit(x,y):
    a=x-x.mean(0);b=y-y.mean(0)
    dot=np.sum(a[:,:2]*b[:,:2]);cross=np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0]);require(np.hypot(dot,cross)>1e-8,'unobservable motion')
    yaw=np.arctan2(cross,dot);R=Rotation.from_euler('z',yaw).as_matrix();return R,y.mean(0)-R@x.mean(0)
def sensor(base):
    s=read(base/'sensor/live-receipt.json');local=[(int(l.split()[0]),list(map(float,l.split()[1:]))) for l in (base/'sensor/local.txt').read_text().splitlines()];imus=[(int(l.split()[0]),list(map(float,l.split()[1:]))) for l in (base/'sensor/imu.txt').read_text().splitlines()]
    require(len(local)==s['local_count'] and len(imus)==s['imu_count'],'sensor counts');return s,local,imus
def motion_candidates(local,fixes,imu_ticks,boot,rule,lever):
    # Each pair is available only after both LIO brackets and the source GNSS fix have arrived.
    lts=[n for n,p in local];pairs=[]
    for e in fixes:
        n=int(e['source_ns'])
        if n<=boot:continue
        i=bisect.bisect_left(lts,n)
        if i==0 or i==len(lts):continue
        u,v=lts[i-1:i+1]
        if max(n-u,v-n)>rule['max_bracket_ns']:continue
        k=bisect.bisect_left(imu_ticks,v+50000000)
        if k==len(imu_ticks):continue
        delivery=max(int(e['delivery_ns']),imu_ticks[k]);pa=np.array(local[i-1][1]);pb=np.array(local[i][1]);alpha=(n-u)/(v-u)
        Q=Slerp([0.,1.],Rotation.from_quat([pa[3:],pb[3:]]))([alpha]);x=(1-alpha)*pa[:3]+alpha*pb[:3]+Q.apply(lever)[0]
        pairs.append((delivery,n,v,x,np.array(e['position_m'])))
    pairs.sort(key=lambda p:(p[0],p[1]))
    return pairs
def qualify(pairs,rule):
    n=len(pairs);i=int(n*rule['train_fraction'])
    if n<rule['min_pairs'] or i<2 or n-i<2:return None
    x=np.array([p[3] for p in pairs]);y=np.array([p[4] for p in pairs]);train=float(np.linalg.norm(x[i-1,:2]-x[0,:2]));val=float(np.linalg.norm(x[-1,:2]-x[i-1,:2]))
    if train<rule['min_train_baseline_m'] or val<rule['min_validation_baseline_m']:return None
    R,t=fit(x[:i],y[:i]);Rall,tall=fit(x,y);train_err=errors(x[:i]@R.T+t-y[:i]);hold=errors(x[i:]@R.T+t-y[i:]);delta=float(Rotation.from_matrix(R.T@Rall).magnitude()*180/np.pi)
    if max(train_err['xy_rmse_m'],hold['xy_rmse_m'])>rule['max_xy_rmse_m'] or max(train_err['z_rmse_m'],hold['z_rmse_m'])>rule['max_z_rmse_m'] or delta>rule['max_yaw_delta_deg']:return None
    # Use training fit unchanged; disjoint validation is not fit data.
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=t
    return dict(delivery_ns=str(pairs[-1][0]),last_source_ns=str(max(p[1] for p in pairs)),last_lio_source_ns=str(max(p[2] for p in pairs)),first_source_ns=str(pairs[0][1]),pairs=n,train_pairs=i,holdout_pairs=n-i,train_baseline_m=train,validation_baseline_m=val,train=train_err,holdout=hold,yaw_deg=float(np.degrees(np.arctan2(R[1,0],R[0,0]))),yaw_train_all_delta_deg=delta,enu_hf=posevec(T),source='Seq2 real fixed GNSS + arrived LIO pairs only; no map, no survey',query_truth_read=False)
def first_alignment(local,fixes,ticks,boot,rule,lever):
    pp=motion_candidates(local,fixes,ticks,boot,rule,lever)
    # Test by complete event batches; no future pairs released before their availability.
    for i in range(rule['min_pairs'],len(pp)+1):
        if i<len(pp) and pp[i-1][0]==pp[i][0]:continue
        q=qualify(pp[:i],rule)
        if q:return q
    raise ValueError('no qualified motion alignment')
def manifest(root):
    return {str(p.relative_to(root)):sha(p.read_bytes()) for p in sorted(root.rglob('*')) if p.is_file() and p.name!='manifest.json'}
def check_manifest(root):
    m=read(root/'manifest.json');require(m['files']==manifest(root) and not m['query_truth_read'],'fixture integrity');return m
def main(a):
    r=request();prior=read(HERE/'a2c0c1-request.json');a.cache.mkdir(parents=True,exist_ok=True);base=a.out/'base';mp=a.out/'map';base.mkdir(parents=True,exist_ok=True);mp.mkdir(parents=True,exist_ok=True)
    # Do not copy Seq1 map data, map approval, delivered map poses or survey data into base.
    with zipfile.ZipFile(get(r['fixture'],a.cache)) as z:
        old=json.loads(z.read('fixture-manifest.json'))
        require(all(sha(z.read(k))==v for k,v in old['files'].items()),'previous fixture hashes')
        (base/'sensor').mkdir(exist_ok=True)
        for k in ('sensor/local.txt','sensor/imu.txt','sensor/live-receipt.json'):(base/k).write_bytes(z.read(k))
        georef=json.loads(z.read('georef.json'));maps=json.loads(z.read('map-replay.json'))['maps']
        require(len(maps)==547 and georef['qualified'] and not georef['query_fit'],'prior qualified map source')
    s,local,imus=sensor(base);ticks=[n for n,_ in imus];boot=int(s['bootstrap_ns'])
    t,v=sidecar(a.official/'data/construction_seq2/rtk.txt',prior['sidecar_seq2']);groups=run_groups(t,v);require([len(g) for g in groups]==[1121,261],'GNSS fixed groups')
    origin=v[groups[0][0],:3].tolist();xyz=enu(v[:,:3],origin);rows=[];counts=dict(nonfixed=0,pre_tape=0,tail=0,available=0)
    for n,val,p in zip(t,v,xyz):
        n=int(n)
        if int(val[3])!=4:counts['nonfixed']+=1;continue
        if n<ticks[0]:counts['pre_tape']+=1;continue
        k=bisect.bisect_left(ticks,n+r['delay_ns'])
        if k==len(ticks):counts['tail']+=1;continue
        require(0<=ticks[k]-n-r['delay_ns']<=s['max_imu_tick_ns'],'causal GNSS tick')
        rows.append(dict(source_ns=str(n),delivery_ns=str(ticks[k]),position_m=p.tolist(),lat_lon_h=val[:3].tolist(),blt_std_m=float(val[4]),frame='enu_ellipsoid',status=4))
    counts['available']=len(rows);require(sum(counts.values())==len(t),'all sidecar rows accounted')
    gap=(int(t[groups[0][-1]]),int(t[groups[1][0]]))
    write(base/'gnss-all.json',dict(rows=rows,origin=origin,source_sha256=prior['sidecar_seq2']['sha256'],counts=counts,outage_ns=list(map(str,gap)),source='actual sidecar fixed status; 50 ms controlled delivery'))
    init=first_alignment(local,rows,ticks,boot,r['motion_init'],np.array(prior['antenna_in_imu_m']));reg=int(init['delivery_ns']);require(reg<gap[0],'motion heading before outage')
    # Input GNSS fixes used for initialization (or arriving before it) are never reused as factors.
    g=[e for e in rows if int(e['source_ns'])>reg];require(all(int(e['delivery_ns'])>reg for e in g),'no startup reuse')
    init.update(post_registration_factor_count=len(g),withheld_startup_or_inflight=len(rows)-len(g))
    write(base/'motion-init.json',init)
    write(base/'manifest.json',dict(files=manifest(base),query_truth_read=False,no_map=True,promotion=False))
    # Exact WGS84 change-of-tangent-frame; no approximation or query trajectory fit.
    o=np.array(georef['origin_lat_lon_ellipsoid_h']);N=np.eye(4);N[:3,:3]=frame(origin)@frame(o).T;N[:3,3]=enu(o[None,:],origin)[0];T=N@np.array(georef['T_enu_map'])
    full=[e for e in maps if int(e['source_ns'])>reg];margin=r['sparse_margin_s']*10**9;sparse=[e for e in full if gap[0]-margin<=int(e['source_ns'])<=gap[1]+margin]
    require(len(full)==547 and 0<len(sparse)<len(full),'map coverage selection')
    write(mp/'map-input.json',dict(enu_map=posevec(T),map_id=georef['map_id'],map_sha256=georef['map_sha256'],full=full,sparse=sparse,selection=dict(type='controlled outage and boundary time mask, not spatial tile coverage',start_ns=str(gap[0]-margin),end_ns=str(gap[1]+margin)),query_truth_read=False,original_map_startup_seed_included=False))
    write(mp/'manifest.json',dict(files=manifest(mp),query_truth_read=False,promotion=False))
    receipt=dict(init=init,gnss_counts=counts,first_fix_origin=origin,outage_s=(gap[1]-gap[0])*1e-9,full_map_count=len(full),sparse_map_count=len(sparse),map_withheld_count=len(full)-len(sparse),local_boot_s=(boot-ticks[0])*1e-9,enu_registration_s=(reg-ticks[0])*1e-9,base_manifest=check_manifest(base),map_manifest=check_manifest(mp),promotion=False)
    write(a.out/'preflight.json',receipt);print(json.dumps(receipt),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('cache','official','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    main(p.parse_args())
