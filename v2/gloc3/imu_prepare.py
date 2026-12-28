"""Derive causal gravity from checksum-locked bags (no query reference input).
Same 24 opaque IDs as GLoc-0C. Separate solver and point witness arrays.
JEPLO database: real independent mapping-session keyframes only.
Koide database: virtual angular-occlusion views derived solely from publisher map.
"""
from pathlib import Path as P
import sys,json,hashlib,subprocess,sqlite3,zipfile,stat,shutil,urllib.parse,urllib.request
from decimal import Decimal
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from rosbags.typesys import Stores,get_typestore,get_types_from_msg
from geometry import dump,sha,voxel,rigid

mode,geom,work,inp,hold,ev=sys.argv[1:7];geom,work,inp,hold,ev=map(P,(geom,work,inp,hold,ev))
for d in (work,inp,hold,ev):d.mkdir(parents=True,exist_ok=True)
cfg=json.loads((P(__file__).parent/'source-lock.json').read_text())[mode]
src_receipts=[];report={'mode':mode,'status':'started','sources':src_receipts}
def report_save():dump(ev/'prep-evidence.json',report)
def dl(k):
    x=cfg[k];p=work/x['file'];p.parent.mkdir(parents=True,exist_ok=True)
    url=cfg['source_base']+urllib.parse.quote(x['file'])
    if mode.startswith('koide'):
        with urllib.request.urlopen('https://zenodo.org/api/records/10122133',timeout=60) as f:meta=json.load(f)
        item=next(a for a in meta['files'] if a['key']==x['file']);assert item['size']==x['bytes'];url=item['links']['self']
    subprocess.run(['curl','-fsSL','--retry','3','--retry-delay','3','--connect-timeout','30','--max-time','1800','-o',str(p),url],check=True)
    assert p.stat().st_size==x['bytes'] and sha(p)==x['sha256'],p.name
    src_receipts.append({'name':x['file'],'bytes':x['bytes'],'sha256':x['sha256']});report_save();return p
def dbfiles(p):
    if p.suffix=='.db3':return [p]
    out=[];d=work/'unpacked';d.mkdir(exist_ok=True)
    with zipfile.ZipFile(p) as f:
        entries=[i for i in f.infolist() if not i.is_dir() and P(i.filename).suffix=='.db3']
        assert entries and sum(i.file_size for i in entries)<8*1024**3
        for i in entries:
            path=P(i.filename);assert not path.is_absolute() and '..' not in path.parts and not stat.S_ISLNK(i.external_attr>>16)
            t=d/path;t.parent.mkdir(parents=True,exist_ok=True)
            with f.open(i) as a,t.open('wb') as b:shutil.copyfileobj(a,b,1024**2)
            assert t.stat().st_size==i.file_size;out.append(t)
    return sorted(out)
ts=get_typestore(Stores.ROS2_HUMBLE)
defs={}
defs.update(get_types_from_msg('uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n','livox_ros_driver2/msg/CustomPoint'))
defs.update(get_types_from_msg('std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points\n','livox_ros_driver2/msg/CustomMsg'))
ts.register(defs)
def stamp(msg):return int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
def xyz(msg,typ):
    if typ=='livox_ros_driver2/msg/CustomMsg':
        x=np.asarray([(p.x,p.y,p.z) for p in msg.points],dtype=np.float32).reshape(-1,3)
        assert len(x)==msg.point_num
    else:
        assert typ=='sensor_msgs/msg/PointCloud2';f={p.name:p for p in msg.fields};dt={7:'f4',8:'f8'};v=[]
        for k in 'xyz':
            p=f[k];dtype=np.dtype(('>' if msg.is_bigendian else '<')+dt[p.datatype])
            if msg.width==0 or msg.height==0:v.append(np.empty((0,),dtype=np.float32))
            else:v.append(np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,offset=p.offset,strides=(msg.row_step,msg.point_step)).ravel())
        x=np.stack(v,axis=1).astype(np.float32)
    x=x[np.isfinite(x).all(axis=1)];return x[np.any(x!=0,axis=1)]
def vec(p):return (p.x,p.y,p.z)
def open_bags(bags,with_imu):
    conns=[];entries=[];imus=[]
    for db in sorted(bags):
        c=sqlite3.connect('file:'+urllib.parse.quote(str(db.resolve()),safe='/')+'?mode=ro&immutable=1',uri=True);idx=len(conns);conns.append(c)
        topics={row[1]:(row[0],row[2],row[3]) for row in c.execute('select id,name,type,serialization_format from topics')}
        tid,typ,fmt=topics[cfg['lidar_topic']];assert fmt=='cdr'
        entries.extend((int(st),idx,typ,int(i)) for i,st in c.execute('select id,timestamp from messages where topic_id=? order by timestamp,id',(tid,)))
        if with_imu:
            tid,typ,fmt=topics[cfg['imu_topic']];assert typ=='sensor_msgs/msg/Imu' and fmt=='cdr'
            for bag_ns,b in c.execute('select timestamp,data from messages where topic_id=? order by timestamp,id',(tid,)):
                msg=ts.deserialize_cdr(b,typ)
                imus.append((stamp(msg),int(bag_ns),*vec(msg.linear_acceleration),*vec(msg.angular_velocity)))
    entries.sort();imus.sort(key=lambda x:x[0]);return conns,entries,imus
def get(conns,e):
    bag_ns,ci,typ,mid=e;raw=conns[ci].execute('select data from messages where id=?',(mid,)).fetchone()[0]
    msg=ts.deserialize_cdr(raw,typ);return xyz(msg,typ),stamp(msg),bag_ns
def select(n,count):return np.unique(np.linspace(0,n-1,min(count,n),dtype=int))
def gravity(imu_h,imu_b,acc,gyro,h,b):
    # No future source timestamp or future delivery time.
    l=np.searchsorted(imu_h,h-250_000_000,'left');r=np.searchsorted(imu_h,h,'right')
    ok=np.flatnonzero(imu_b[l:r]<=b)+l
    if len(ok)<8:return {'valid':False,'reason':'insufficient_causal_samples','samples':len(ok)}
    a=acc[ok];g=gyro[ok];n=np.linalg.norm(a,axis=1);gn=np.linalg.norm(g,axis=1)
    finite=np.isfinite(a).all(1)&np.isfinite(g).all(1)&(n>1e-6);a=a[finite];n=n[finite];gn=gn[finite];ok=ok[finite]
    if len(n)<8:return {'valid':False,'reason':'nonfinite_or_zero_accel','samples':len(n)}
    med=float(np.median(n));unit='m/s2' if 6<med<14 else ('g' if .6<med<1.4 else 'unrecognized')
    expected=9.806 if unit=='m/s2' else 1.
    v=(a/n[:,None]).mean(0);strength=float(np.linalg.norm(v))
    if strength<1e-6:return {'valid':False,'reason':'cancelled_accel_direction','samples':len(n)}
    v/=strength
    angles=np.degrees(np.arccos(np.clip((a/n[:,None])@v,-1,1)))
    Rli=Rotation.from_quat(cfg['q_lidar_imu_xyzw']).as_matrix()
    up=Rli@v;up/=max(np.linalg.norm(up),1e-9)
    # Single-vector alignment: fixes roll/pitch and leaves absolute heading unknown.
    R=Rotation.align_vectors([[0.,0.,1.]],[up])[0].as_matrix()
    age=float((h-imu_h[ok[-1]])/1e9);spread=float(np.percentile(angles,90));cv=float(np.std(n)/med);gmed=float(np.median(gn))
    valid=bool(unit!='unrecognized' and .75<=med/expected<=1.25 and cv<=.15 and spread<=12 and gmed<=1.2 and age<=.05 and strength>.9)
    T=np.eye(4);T[:3,:3]=R
    assert rigid(T)
    return {'valid':valid,'reason':'ok' if valid else 'dynamic_or_stale_gravity','samples':len(n),'accel_units_inferred':unit,'median_accel_norm':med,'accel_cv':cv,'direction_spread_p90_deg':spread,'gyro_norm_median':gmed,'newest_age_s':age,'up_lidar':up.tolist(),'T_level_query':T.tolist()}
def tum(p):
    lines=[l.split() for l in p.read_text().splitlines() if l.strip() and not l.lstrip().startswith('#')]
    t=np.array([int(Decimal(l[0])*10**9) for l in lines],dtype=np.int64);v=np.array([[float(s) for s in l[1:]] for l in lines])
    assert v.shape==(len(t),7) and np.all(np.diff(t)>0) and np.isfinite(v).all()
    return t,v
def mapping_anchors(adir):
    c,e,_=open_bags(dbfiles(dl('map_bag')),False);t,v=tum(dl('map_gt'))
    records=[]
    try:
        for idx in select(len(e),120):
            x,h,_=get(c,e[idx]);j=int(np.searchsorted(t,h));i=min({max(0,j-1),min(j,len(t)-1)},key=lambda i:abs(int(t[i])-h))
            if h<t[0] or h>t[-1] or abs(int(t[i])-h)>25_000_000 or len(x)<100:continue
            # Mapping-only MoCap is a known map anchor pose, never query truth.
            R=Rotation.from_quat(v[i,3:]).as_matrix();center=v[i,:3];view=voxel(x@R.T,.15,14000)
            k=len(records);np.save(adir/f'a{k:03d}.npy',view);records.append({'id':k,'center':center.tolist(),'points':len(view),'kind':'real_mapping_session_scan'})
    finally:
        for x in c:x.close()
    assert len(records)>=10;return records,{'kind':'real_mapping_session_scan','mapping_scans':len(records),'map_session':'EIL_Mask1 only'}
def virtual_anchors(m,adir):
    outdoor=mode=='koide-outdoor';step=8. if outdoor else 4.;radius=40. if outdoor else 15.;cap=320 if outdoor else 256
    v=voxel(m,.20 if outdoor else .12);xy=v[:,:2]
    cells,counts=np.unique(np.floor(xy/step).astype(int),axis=0,return_counts=True);cells=cells[counts>=80]
    centers=(cells+.5)*step;original=len(centers);max_centers=cap if outdoor else cap//4
    if len(centers)>max_centers:
        idx=[0];d=np.sum((centers-centers[0])**2,axis=1)
        for _ in range(max_centers-1):
            j=int(np.argmax(d));idx.append(j);d=np.minimum(d,np.sum((centers-centers[j])**2,axis=1))
        centers=centers[idx]
    tree=cKDTree(xy);records=[]
    for center in centers:
        floor=v[tree.query_ball_point(center,step*1.1)]
        if len(floor)<30:continue
        z=float(np.quantile(floor[:,2],.12)+ (1.1 if outdoor else .9));c=np.r_[center,z];x=v[tree.query_ball_point(center,radius)]-c
        rr=np.linalg.norm(x,axis=1);keep=(rr>.3)&(rr<radius)&(np.abs(x[:,2])<12);x=x[keep];rr=rr[keep]
        if len(x)<100:continue
        az=np.arctan2(x[:,1],x[:,0]);el=np.arctan2(x[:,2],np.linalg.norm(x[:,:2],axis=1))
        # Nearest occupied angular ray (approximate visibility, not sensor simulation).
        key=np.floor((az+np.pi)/np.deg2rad(1.)).astype(int)*181+np.floor((el+np.pi/2)/np.deg2rad(1.)).astype(int)
        order=np.argsort(rr,kind='stable');_,idx=np.unique(key[order],return_index=True);x=x[order[idx]]
        az=np.arctan2(x[:,1],x[:,0])
        directions=[None] if outdoor else [0,np.pi/2,np.pi,-np.pi/2]
        for yaw in directions:
            y=x if yaw is None else x[np.abs(np.arctan2(np.sin(az-yaw),np.cos(az-yaw)))<=np.deg2rad(55)]
            y=voxel(y,.25 if outdoor else .15,14000)
            if len(y)<100:continue
            k=len(records);np.save(adir/f'a{k:03d}.npy',y);records.append({'id':k,'center':c.tolist(),'points':len(y),'kind':'map_only_virtual_view','view_yaw_deg':None if yaw is None else float(np.rad2deg(yaw))})
    assert records
    return records,{'kind':'map_only_virtual_view','xy_grid_m':step,'xy_grid_cells':original,'retained_centers':len(centers),'index_cap':cap,'radius_m':radius,'height_hypothesis':'local 12th percentile z + nominal sensor height (not query pose)','angular_ray_deg':1,'indoor_yaw_views':None if outdoor else 4}
try:
    old=json.loads((geom/'manifest.json').read_text());assert old['mode']==mode and sha(geom/'map.npy')==old['map_sha256']
    m=np.load(geom/'map.npy',allow_pickle=False);np.save(inp/'map.npy',m);assert len(old['queries'])==24
    conns,e,imus=open_bags(dbfiles(dl('query')),True);assert imus
    # Preserve integer ns rather than a float64 mixed timestamp array.
    ih=np.array([row[0] for row in imus],dtype=np.int64);ib=np.array([row[1] for row in imus],dtype=np.int64);acc=np.array([row[2:5] for row in imus]);gyro=np.array([row[5:8] for row in imus])
    oldq={q['id']:q for q in old['queries']};chosen=select(len(e),24);ids=np.random.default_rng(61228).permutation(len(chosen));qmeta=[]
    try:
        for j,k in enumerate(chosen):
            id=f'q{ids[j]:04d}';p=geom/(id+'.npy');assert sha(p)==oldq[id]['sha256'];raw,h,b=get(conns,e[k]);assert np.array_equal(raw,np.load(p,allow_pickle=False)),id
            g=gravity(ih,ib,acc,gyro,h,b)
            rng=np.random.default_rng(int.from_bytes(hashlib.sha256((mode+id+'GLoc2B').encode()).digest()[:8],'little'));perm=rng.permutation(len(raw));n=3*len(raw)//4
            solver=raw[perm[:n]];witness=raw[perm[n:]]
            if g['valid']:solver=(solver@np.array(g['T_level_query'])[:3,:3].T).astype(np.float32)
            else:solver=np.empty((0,3),np.float32)
            np.save(inp/(id+'.npy'),solver);np.save(hold/(id+'.npy'),witness)
            qmeta.append({'id':id,'n':len(raw),'solver':n,'witness':len(witness),'gravity':g,'source_sha256':sha(p),'solver_sha256':sha(inp/(id+'.npy')),'witness_sha256':sha(hold/(id+'.npy'))})
    finally:
        for c in conns:c.close()
    adir=inp/'anchors';adir.mkdir(exist_ok=True)
    anchors,desc=mapping_anchors(adir) if mode=='jeplo' else virtual_anchors(m,adir)
    qmeta.sort(key=lambda q:q['id'])
    manifest={'mode':mode,'scope':'G1_causal_IMU_gravity_no_position_yaw_or_query_reference','source_artifact_id':cfg['geometry']['id'],'map_points':len(m),'map_sha256':sha(inp/'map.npy'),'queries':qmeta,'anchors':anchors,'index_description':desc,'gravity_extrinsic_xyzw':cfg['q_lidar_imu_xyzw'],'source_receipts':src_receipts}
    dump(inp/'manifest.json',manifest);dump(hold/'manifest.json',{'mode':mode,'queries':[{'id':q['id'],'n':q['witness'],'sha256':q['witness_sha256']} for q in qmeta]})
    report.update(status='prepared',query_identity_verified=24,imu_samples=len(imus),gravity_valid=sum(q['gravity']['valid'] for q in qmeta),gravity_reject_reasons=[{'id':q['id'],**q['gravity']} for q in qmeta if not q['gravity']['valid']],map_points=len(m),anchors=len(anchors),index_description=desc)
except Exception as e:
    report.update(status='failed',error=repr(e)[:1500]);raise
finally:
    report_save();print(json.dumps(report,indent=2),flush=True)
