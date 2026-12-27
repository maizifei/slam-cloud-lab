"""Read-only targeted Mag4D D07 cross-session asset preflight, not a localization result."""
import csv,json,hashlib,os,sys,subprocess,tempfile,math
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial import cKDTree
from prepare import HERE,read,digest
S=read(HERE/'e05-request.json')['D07']
def md5(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'md5').hexdigest()
def read_pose(p):
    with p.open() as f:
        rr=csv.DictReader(f);a=np.array([[float(x[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for x in rr])
    assert len(a)>100 and np.isfinite(a).all() and (np.diff(a[:,0])>0).all()
    err=float(np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1)))
    assert err<1e-5
    return a,err
def ply(p):
    with p.open('rb') as f:
        hdr=[]
        for _ in range(256):
            l=f.readline(4096);assert l
            h=l.decode('ascii').strip();hdr.append(h)
            if h=='end_header':break
        offset=f.tell()
    assert hdr[-1]=='end_header' and 'format binary_little_endian 1.0' in hdr
    assert [s for s in hdr if s.startswith('property ')]==['property double x','property double y','property double z']
    n=int(next(x.split()[-1] for x in hdr if x.startswith('element vertex ')))
    assert p.stat().st_size-offset==n*24 and n>1000
    a=np.memmap(p,dtype='<f8',mode='r',offset=offset,shape=(n,3));assert np.isfinite(a).all()
    return a
def main(provider,out):
    sys.path.insert(0,str(provider/'v2/data/plugins'))
    import gdrive
    ref_lock=read(provider/'v2/data/mag4d/reference-map-lock.json')
    path=S['map'];bs=S['query'];bag='bags/'+bs+'/'+bs+'_0.db3';meta='bags/'+bs+'/metadata.yaml'
    mref='poses/circle_day_fwd_rev_06.csv';qref='poses/'+bs+'.csv'
    paths=[path,mref,qref,meta,bag]
    locked={x['path']:x for x in ref_lock['files']}
    r1=HERE/'e05-d07-r1.json'
    if r1.exists():
        prior=read(r1)
        assert digest(Path(gdrive.__file__))==prior['provider_code_sha256']
        for x in prior['files']:
            if x['path'] in locked:assert all(x[k]==locked[x['path']][k] for k in ('bytes','md5','sha256'))
            locked[x['path']]=x
    assert locked[path]['bytes']==S['map_bytes'] and locked[path]['sha256']==S['map_sha256']
    out.mkdir(parents=True,exist_ok=True)
    receipt=dict(stage='E05-A-D07',query=bs,map_track='circle_day_fwd_rev_06',source_revision=S['source_ref'],
        registration_ready=False,source_access=False,full_query_bag_downloaded=False,independent_gt=False,formal_accuracy=False,promotion=False,
        files=[],provider_code_sha256=digest(Path(gdrive.__file__)))
    def save():(out/'preflight.json').write_text(json.dumps(receipt,indent=2)+'\n')
    save()
    with tempfile.TemporaryDirectory(prefix='e05-mag4d-') as tmp:
        tmp=Path(tmp);conf=tmp/'rclone.conf';conf.touch(mode=0o600)
        secret=os.environ.pop('RCLONE_SECRET','')
        conf.write_text(gdrive.config(secret,S['remote']));del secret
        def run(cmd,t=120):
            q=subprocess.run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','2','--contimeout','15s','--timeout','60s',*cmd],capture_output=True,timeout=t)
            if q.returncode:raise RuntimeError('scoped rclone command failed (credentials and raw logs suppressed)')
            return q.stdout
        base=S['remote']+':'+S['directory']+'/'
        files={}
        for i,path in enumerate(paths):
            v=json.loads(run(['lsjson','--stat','--hash',base+path]))
            assert isinstance(v,dict) and not v['IsDir'] and int(v['Size'])>0
            hs=v.get('Hashes',{});h=hs.get('MD5') or hs.get('md5')
            assert h and len(h)==32
            lock=dict(path=path,bytes=int(v['Size']),md5=h,downloaded=False)
            if path in locked:
                a=locked[path];assert a['bytes']==lock['bytes'] and a['md5']==h
            # The 9.8GB bag is intentionally not downloaded at preflight.
            if path==bag:assert lock['bytes']==S['query_bag_bytes']
            else:
                assert lock['bytes']<=100*1024**2
                p=tmp/('asset'+str(i)+Path(path).suffix)
                run(['copyto',base+path,str(p)],t=300)
                assert p.stat().st_size==lock['bytes'] and md5(p)==h
                lock.update(sha256=digest(p),downloaded=True)
                if path in locked:assert lock['sha256']==locked[path]['sha256']
                files[path]=p
            receipt['files'].append(lock);save()
        receipt['source_access']=True;save()
        a=ply(files[S['map']]);mp,mq=read_pose(files[mref]);qp,qq=read_pose(files[qref])
        md=yaml.safe_load(files[meta].read_text())['rosbag2_bagfile_information']
        sensor=next(v for v in md['topics_with_message_count'] if v['topic_metadata']['name']=='/livox/lidar')
        assert md['storage_identifier']=='sqlite3' and sensor['topic_metadata']['type']=='sensor_msgs/msg/PointCloud2'
        n=int(sensor['message_count']);delta=len(qp)-n
        receipt.update(reference_rows=len(qp),query_lidar_count=n,reference_minus_lidar_count=delta,reference_count_matches_metadata=(delta==0))
        start=int(md['starting_time']['nanoseconds_since_epoch'])*1e-9
        duration=int(md['duration']['nanoseconds'])*1e-9
        receipt.update(metadata_duration_s=duration,reference_first_offset_from_bag_start_s=float(qp[0,0]-start),
                       reference_last_offset_from_bag_end_s=float(qp[-1,0]-(start+duration)),
                       reference_dt_s_quantiles=[float(np.percentile(np.diff(qp[:,0]),p)) for p in (0,50,95,100)])
        save()
        origin=np.floor(a.min(axis=0)/100)*100;local=a-origin
        lo=local.min(axis=0);hi=local.max(axis=0)
        tree=cKDTree(local[::8])
        def check(p):
            x=p[:,1:4]-origin
            i=np.linspace(0,len(x)-1,128,dtype=int)
            z=tree.query(x[i],k=1)[0]
            return dict(rows=len(x),duration_s=float(p[-1,0]-p[0,0]),in_bbox_fraction=float(np.mean(np.all((x>=lo)&(x<=hi),axis=1))),
                        sampled_sparse_map_point_distance_m=[float(np.percentile(z,q)) for q in (50,95,99)])
        receipt.update(geometry_preflight=True,map_vertices=len(local),extent_m=(hi-lo).tolist(),float32_local_max_error_m=float(np.max(abs(local.astype('float32').astype('float64')-local))),
                mapping_ref=check(mp),query_ref=check(qp),max_quaternion_norm_error=max(mq,qq),query_lidar_count=int(sensor['message_count']),
                reference_count_matches_metadata=(delta==0),pose_origin_policy='map-only float64 floor minimum to 100m; coordinates suppressed',
                same_frame_spatial_plausibility_only=True,query_scan_end_verified=False,pose_frame_verified=False,map_independent_of_query_verified=False)
        save()
    print('D07 cross-session preflight: source access verified, reference vs metadata count delta',delta,
          '; actual scan-end association and registration remain blocked')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
