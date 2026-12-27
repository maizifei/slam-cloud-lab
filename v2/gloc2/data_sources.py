"""Full source admission pilot; produce compact blind input + evaluator reference.
No algorithm runs or official accuracy admission here. Selected complete bags only.
"""
from pathlib import Path as P
import sys,json,hashlib,subprocess,sqlite3,zipfile,stat,shutil,math,traceback,urllib.parse
import numpy as np
import requests
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from rosbags.typesys import Stores,get_typestore,get_types_from_msg
from plyfile import PlyData
from geometry import dump,sha,voxel,transform
mode,work,out,blind,ref=sys.argv[1:6];work,out,blind,ref=map(P,(work,out,blind,ref))
for d in (work,out,blind,ref):d.mkdir(parents=True,exist_ok=True)
report={'mode':mode,'status':'started','source_files':[],'formal_accuracy_admitted':False}
def save():dump(out/'admission.json',report)
def download(url,dest,size=None,md5=None,expected_sha=None):
    dest.parent.mkdir(parents=True,exist_ok=True)
    if not dest.exists():
        subprocess.run(['curl','--fail','--location','--retry','3','--retry-delay','3','--connect-timeout','30','--max-time','1800','--silent','--show-error','-o',str(dest),url],check=True)
    n=dest.stat().st_size
    if size is not None:assert n==size,(dest,n,size)
    h=sha(dest)
    if expected_sha:assert h==expected_sha,(dest,h,expected_sha)
    if md5:
        with dest.open('rb') as f:actual=hashlib.file_digest(f,'md5').hexdigest()
        assert actual==md5,(dest,actual,md5)
    report['source_files'].append({'name':dest.relative_to(work).as_posix(),'size_bytes':n,'sha256':h,'publisher_md5':md5,'publisher_sha256':expected_sha})
    save();return dest
def req_json(url):
    r=requests.get(url,timeout=60);r.raise_for_status();return r.json()
def extract(z,d,types=None,limit=8*1024**3):
    d.mkdir(parents=True,exist_ok=True);files=[]
    with zipfile.ZipFile(z) as f:
        selected=[i for i in f.infolist() if not i.is_dir() and (types is None or P(i.filename).suffix.lower() in types)]
        assert sum(i.file_size for i in selected)<limit
        for i in selected:
            p=P(i.filename)
            assert not p.is_absolute() and '..' not in p.parts and '\\' not in i.filename and not stat.S_ISLNK(i.external_attr>>16)
            target=d/p;target.parent.mkdir(parents=True,exist_ok=True)
            with f.open(i) as a,target.open('wb') as b:shutil.copyfileobj(a,b,1024*1024)
            assert target.stat().st_size==i.file_size;files.append(target)
    return files
store=get_typestore(Stores.ROS2_HUMBLE)
defs={}
defs.update(get_types_from_msg('uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n','livox_ros_driver2/msg/CustomPoint'))
defs.update(get_types_from_msg('std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points\n','livox_ros_driver2/msg/CustomMsg'))
store.register(defs)
def msg_xyz(msg,typ):
    if typ=='livox_ros_driver2/msg/CustomMsg':
        x=np.asarray([(p.x,p.y,p.z) for p in msg.points],dtype=np.float32).reshape(-1,3)
        assert len(x)==msg.point_num
        extra={'timebase':int(msg.timebase)}
    elif typ=='sensor_msgs/msg/PointCloud2':
        f={p.name:p for p in msg.fields}
        dt={7:'f4',8:'f8'};v=[]
        for k in 'xyz':
            p=f[k];dtype=np.dtype(('>' if msg.is_bigendian else '<')+dt[p.datatype])
            if msg.width==0 or msg.height==0:v.append(np.empty((0,),dtype=np.float32))
            else:v.append(np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,offset=p.offset,strides=(msg.row_step,msg.point_step)).ravel())
        x=np.stack(v,axis=1).astype(np.float32);extra={}
    else:raise ValueError(typ)
    x=x[np.isfinite(x).all(axis=1)]
    # Remove zero placeholders, preserve all other ranges and axes.
    x=x[np.any(x!=0,axis=1)]
    st=int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
    return x,st,str(msg.header.frame_id),extra
def tum(p):
    a=np.loadtxt(p,ndmin=2)
    assert a.shape[1]==8 and len(a)>1 and np.isfinite(a).all(),p
    # Parse absolute decimal timestamps to integer ns (no float cancellation).
    from decimal import Decimal
    t=np.array([int(Decimal(l.split()[0])*10**9) for l in p.read_text().splitlines() if l.strip() and not l.lstrip().startswith('#')],dtype=np.int64)
    assert len(t)==len(a) and np.all(np.diff(t)>0),p
    norm=np.linalg.norm(a[:,4:8],axis=1);assert np.max(np.abs(norm-1))<.02
    return (t,a),{'rows':len(a),'min_ns':int(t[0]),'max_ns':int(t[-1]),'median_dt_s':float(np.median(np.diff(t))/1e9),'quaternion_max_norm_error':float(np.max(np.abs(norm-1))),'xyz_min':a[:,1:4].min(0).tolist(),'xyz_max':a[:,1:4].max(0).tolist()}
def nearest(gt,t):
    if t<=0:return None,None
    ts,a=gt;right=int(np.searchsorted(ts,t));i=min({max(0,right-1),min(right,len(ts)-1)},key=lambda i:abs(int(ts[i])-t))
    d=abs(int(ts[i])-t)/1e9
    if d>.025 or t<ts[0] or t>ts[-1]:return None,d
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(a[i,4:8]).as_matrix();T[:3,3]=a[i,1:4]
    return T,d
def scan_db(dbfiles,topic,gt,count,purpose):
    conns=[];entries=[];info=[]
    try:
        for db in sorted(dbfiles):
            c=sqlite3.connect('file:'+urllib.parse.quote(str(db.resolve()),safe='/')+'?mode=ro&immutable=1',uri=True);conns.append(c)
            assert c.execute('pragma quick_check(1)').fetchone()[0]=='ok'
            topics=[{'id':r[0],'name':r[1],'type':r[2],'format':r[3]} for r in c.execute('select id,name,type,serialization_format from topics')]
            for t in topics:t['messages']=c.execute('select count(*) from messages where topic_id=?',(t['id'],)).fetchone()[0]
            selected=[t for t in topics if t['name']==topic];assert len(selected)==1,(db,topics)
            t=selected[0];assert t['format']=='cdr'
            e=[(int(st),idx,t['type'],int(i)) for i,st in c.execute('select id,timestamp from messages where topic_id=? order by timestamp,id',(t['id'],)) for idx in [len(conns)-1]]
            entries.extend(e);info.append({'file':db.name,'topics':topics,'lidar_messages':len(e),'sqlite_quick_check':'ok'})
        entries.sort();assert entries
        chosen=np.unique(np.linspace(0,len(entries)-1,min(count,len(entries)),dtype=int))
        # Query selection does not inspect GT and names are shuffled, not time ordered.
        rng=np.random.default_rng(61228);opaque=rng.permutation(len(chosen))
        result=[];poses=[];map_parts=[];mins=[];ds=[]
        for j,idx in enumerate(chosen):
            bag_ns,ci,typ,mid=entries[idx];qid=f'q{opaque[j]:04d}';T=None
            try:
                raw=conns[ci].execute('select data from messages where id=?',(mid,)).fetchone()[0]
                msg=store.deserialize_cdr(raw,typ);x,st,frame,extra=msg_xyz(msg,typ)
                T,dt=nearest(gt,st);mins.append((bag_ns-st)/1e9)
                if dt is not None:ds.append(dt)
                record={'id':qid,'bag_ns':bag_ns,'header_ns':st,'frame_id':frame,'points':len(x),'gt_dt_s':dt,'gt_associated':T is not None,**extra}
                if purpose=='map':
                    if T is not None and len(x)>20:map_parts.append(voxel(transform(T,voxel(x,.10,20000)),.10))
                else:
                    np.save(blind/(qid+'.npy'),x)
                    if T is not None:record['T_map_query']=T.tolist()
            except Exception as e:
                record={'id':qid,'bag_ns':bag_ns,'decode_error':repr(e)[:500],'gt_associated':False}
                if purpose=='query':np.save(blind/(qid+'.npy'),np.empty((0,3),dtype=np.float32))
            result.append(record)
        quality={'total_lidar_messages':len(entries),'selected_without_gt':len(chosen),'decode_ok':sum('decode_error' not in x for x in result),'gt_associated':sum(bool(x['gt_associated']) for x in result),'header_minus_record_sign':'record_minus_header','bag_minus_header_median_s':float(np.median(mins)) if mins else None,'nearest_gt_dt_median_s':float(np.median(ds)) if ds else None,'frames':sorted({r['frame_id'] for r in result if 'frame_id' in r}),'db':info}
        return result,quality,map_parts
    finally:
        for c in conns:c.close()
def publish_map(m,records,kind):
    assert len(m)>100 and np.isfinite(m).all()
    np.save(blind/'map.npy',m)
    dump(blind/'manifest.json',{'mode':mode,'scope':kind,'map_points':len(m),'map_sha256':sha(blind/'map.npy'),'queries':[{'id':r['id'],'points':r.get('points',0),'sha256':sha(blind/(r['id']+'.npy'))} for r in sorted(records,key=lambda r:r['id'])]})
    dump(ref/'query-reference.json',{'mode':mode,'scope':'evaluator_only','queries':records})
def jeplo():
    root='https://huggingface.co/api/datasets/ASIG-Lab/JEPLO-Dataset';info=req_json(root);rev=info['sha'];assert len(rev)==40
    files={f['path']:f for f in req_json(root+'/tree/'+rev+'?recursive=true&expand=false') if f.get('type')=='file'}
    report.update(source_revision=rev,license='GPL-3.0 per official dataset card',pose_semantics='TUM T_mocap_lidar, indoor MoCap 100 Hz per official card; common cross-session frame not yet independently confirmed',map_provenance='Mask1 only; map built from sampled scans using mapping-session MoCap; no deskew')
    base='https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset/resolve/'+rev+'/'
    def dl(p,known=None):
        f=files[p];assert known is None or f['size']==known
        lfs=f.get('lfs') or {};return download(base+urllib.parse.quote(p),work/p,f['size'],expected_sha=lfs.get('oid') if len(lfs.get('oid',''))==64 else None)
    dl('README.md')
    seqs={}
    for seq,n in [('EIL_Mask1',207630336),('EIL_Mask2',159834112)]:
        db=dl(f'bags/{seq}/{seq}_0.db3',n);dl(f'bags/{seq}/metadata.yaml');g=dl(f'gt/{seq}.txt')
        gt,desc=tum(g);seqs[seq]=(db,gt);report.setdefault('gt',{})[seq]=desc
    rm,qm,parts=scan_db([seqs['EIL_Mask1'][0]],'/livox/lidar',seqs['EIL_Mask1'][1],120,'map')
    report['mapping']=qm;save();assert parts and qm['decode_ok']>0
    m=voxel(np.concatenate(parts),.10,2000000)
    rq,qq,_=scan_db([seqs['EIL_Mask2'][0]],'/livox/lidar',seqs['EIL_Mask2'][1],24,'query')
    report['query']=qq;publish_map(m,rq,'ideal_mapping_session_only_unconfirmed_common_frame')
    # Evaluator only, not used to crop/select map or queries.
    tree=cKDTree(m);support=[]
    for r in rq:
        if 'T_map_query' not in r:continue
        q=np.load(blind/(r['id']+'.npy'),allow_pickle=False)
        if len(q):
            d,_=tree.query(transform(np.array(r['T_map_query']),voxel(q,.2,3000)),k=1,workers=1)
            support.append({'id':r['id'],'gt_placed_support_0.3m':float(np.mean(d<=.3))})
    dump(ref/'frame_consistency_diagnostic.json',support)
    report['map_points']=len(m);report['status']='source_and_format_qualified_pending_common_frame_and_deskew' if qm['decode_ok']==qm['selected_without_gt'] and qq['decode_ok']==qq['selected_without_gt'] and qq['gt_associated'] else 'partial_format_qualification'
def koide():
    cfg={
      'koide-outdoor':('outdoor_kidnap_a.zip',650850753,'3c6941b8c70ca41c79dae83758632625','map_outdoor_kidnap.ply',23780722,'562b607124bc31bbfc4c96eaaf47bbfb','outdoor_kidnap','/livox/points'),
      'koide-indoor':('indoor_kidnap_02.zip',1692338769,'8b68cd8d90bf623181e9353b1c94df35','map_indoor_easy.ply',5158965,'ca12f43d9f481bc11ecb203b3661b414','indoor_kidnap_02','/points2/decompressed')}
    z,zn,zm,m,mn,mm,seq,topic=cfg[mode]
    info=req_json('https://zenodo.org/api/records/10122133');files={x['key']:x for x in info['files']}
    report.update(doi=info.get('doi'),license=info.get('metadata',{}).get('license'),pose_semantics='publisher T_map_lidar TUM, batch-registration and IMU reference (not independent MoCap)',map_provenance='publisher prior geometry map '+m)
    def dl(name,n,md5):
        x=files[name];assert x['size']==n and x['checksum']=='md5:'+md5
        url=x['links']['self'];return download(url,work/name,n,md5)
    mp=dl(m,mn,mm);zg=dl('gt.zip',1036441,'ab2a80dc1d06767b7c3ce1893f3020b0');zz=dl(z,zn,zm)
    gs=extract(zg,work/'gt',None,50*1024**2)
    report['gt_archive_entries']=[str(p.relative_to(work)) for p in gs]
    candidates=[p for p in gs if p.suffix.lower() in ('.txt','.tum','.csv') and p.stem in (seq,seq+'_gt','gt_'+seq,seq+'_tum','gt_'+seq+'_tum')]
    if not candidates:candidates=[p for p in gs if seq in p.stem and p.suffix.lower() in ('.txt','.tum','.csv')]
    assert len(candidates)==1,report['gt_archive_entries']
    gt,desc=tum(candidates[0]);report['gt']=desc;save()
    bags=extract(zz,work/'bag',{'.db3','.yaml','.mcap'})
    report['archive_members']=[{'name':str(p.relative_to(work)), 'bytes':p.stat().st_size} for p in bags];save()
    db=[p for p in bags if p.suffix=='.db3'];assert db,'bag storage not SQLite: '+repr(report['archive_members'])
    ply=PlyData.read(str(mp));v=ply['vertex'].data;x=np.stack([v[i] for i in 'xyz'],axis=1).astype(np.float32);m=x[np.isfinite(x).all(axis=1)]
    rq,qq,_=scan_db(db,topic,gt,24,'query');report['query']=qq;report['map_points']=len(m);publish_map(m,rq,'publisher_prior_map')
    report['status']='source_and_format_qualified_pending_pose_reference_review' if qq['decode_ok']==qq['selected_without_gt'] and qq['gt_associated'] else 'partial_format_qualification'
try:
    if mode=='jeplo':jeplo()
    else:koide()
except Exception as e:
    report['status']='blocked_or_partial';report['error']=repr(e)[:1500];save();traceback.print_exc();raise
finally:
    save();print(json.dumps(report,indent=2),flush=True)
if report['status']=='partial_format_qualification':sys.exit(2)
