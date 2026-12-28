"""R4: direct fixed-tolerance scan-start association; verify exact R3 geometry and score explicit frame/time hypotheses."""
from pathlib import Path
import sys,os,json,hashlib,sqlite3,tempfile,shutil,subprocess,csv
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import HERE,read,digest,pose
from e05_d07_scan import scaninfo,mutual,field
from e05_mag4d import S,read_pose,ply,md5
from controlled import write_pcd

def verify_r3(root,Q):
    for sub,key in [('consumer/index.json','r3_consumer_index_sha256'),('evaluator/index.json','r3_evaluator_index_sha256'),('association/qualification.json','r3_qualification_sha256')]:
        assert digest(root/sub)==Q[key]
    c=read(root/'consumer/index.json');e=read(root/'evaluator/index.json');a=read(root/'association/qualification.json')
    assert c['diagnostic_only'] and not c['formal_accuracy'] and not a['registration_ready'] and e['consumer_index_sha256']==Q['r3_consumer_index_sha256']
    assert len(c['queries'])==len(e['reference'])==Q['query_samples']
    assert digest(root/'consumer'/c['map'])==c['map_sha256']
    for x in c['queries']:
        assert digest(root/'consumer'/x['file'])==x['sha256']
    return c,e,a

def variant(v,origin,t):
    a=v[1:].copy();a[:3]-=origin
    b=pose(a)@t
    return a.tolist(),np.r_[b[:3,3],R.from_matrix(b[:3,:3]).as_quat()].tolist()

def main(provider,r3,out):
    Q=read(HERE/'e05-d07-r4.json')
    witness=verify_r3(r3,Q)
    from rosbags.typesys import Stores,get_typestore
    store=get_typestore(Stores.ROS2_JAZZY)
    sys.path.insert(0,str(provider/'v2/data/plugins'))
    import gdrive
    assert digest(Path(gdrive.__file__))==Q['provider_code_sha256']
    out.mkdir(parents=True,exist_ok=True);summary=out/'evidence';summary.mkdir()
    result=dict(stage=Q['stage'],registration_ready=False,source_access=False,full_query_bag_downloaded=False,pose_frame_verified=False,
                independent_gt=False,formal_accuracy=False,promotion=False,files=[],timing_association_scan_start=False,diagnostic_only=True)
    def save():(summary/'qualification.json').write_text(json.dumps(result,indent=2)+'\n')
    save()
    with tempfile.TemporaryDirectory(prefix='e05-d07-source-',dir=os.environ.get('RUNNER_TEMP')) as t:
        t=Path(t);conf=t/'rclone.conf';conf.touch(mode=0o600);conf.write_text(gdrive.config(os.environ.pop('RCLONE_SECRET',''),S['remote']))
        base=S['remote']+':'+S['directory']+'/'
        paths={}
        for i,a in enumerate(Q['files']):
            name=a['path'];dst=t/('asset-'+str(i)+Path(name).suffix)
            assert shutil.disk_usage(t).free>a['bytes']+Q['disk_headroom_bytes'],'insufficient source disk budget'
            try:
                p=subprocess.run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','3','--contimeout','15s','--timeout','90s','copyto',base+name,str(dst)],
                    stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,timeout=Q['download_timeout_s'] if name.endswith('.db3') else 300)
            except subprocess.TimeoutExpired:raise RuntimeError('scoped download timed out') from None
            if p.returncode:raise RuntimeError('scoped download failed (raw log suppressed)')
            assert dst.stat().st_size==a['bytes'] and md5(dst)==a['md5']
            s=digest(dst) if not name.endswith('.db3') else None
            if s is None:
                with dst.open('rb') as f:s=hashlib.file_digest(f,'sha256').hexdigest()
            if a.get('sha256'):assert s==a['sha256']
            paths[name]=dst;result['files'].append(dict(path=name,bytes=a['bytes'],md5=a['md5'],sha256=s));save()
            print('source verified',name,a['bytes'],flush=True)
        conf.unlink(missing_ok=True)
        result.update(source_access=True,full_query_bag_downloaded=True);save()
        qp,_=read_pose(paths['poses/'+S['query']+'.csv']);assert len(qp)==Q['expected_reference_rows']
        bag=paths['bags/'+S['query']+'/'+S['query']+'_0.db3'];rec=[]
        with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            topic=db.execute("SELECT id,type FROM topics WHERE name='/livox/lidar'").fetchall()
            assert len(topic)==1 and topic[0][1]=='sensor_msgs/msg/PointCloud2'
            for mid,stamp,buf in db.execute('SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY id',(topic[0][0],)):
                m=store.deserialize_cdr(buf,topic[0][1]);lo,hi,h=scaninfo(m)
                rec.append((mid,stamp,lo,hi,h,int(m.width)))
            scan=np.array(rec,dtype=np.int64);assert len(scan)==Q['expected_lidar_count']
            c,e,a=witness
            tol=Q['association_tolerance_s']
            start,end,header=[scan[:,i].astype(float)*1e-9 for i in (2,3,4)]
            assert all((np.diff(x)>0).all() for x in (start,end,header))
            idx,delta,ok=mutual(start,qp[:,0],tol)
            hi,hd,ho=mutual(header,qp[:,0],tol)
            ei,ed,eo=mutual(end,qp[:,0],Q['candidate_tolerance_s'])
            span=scan[:,3]-scan[:,2];hdiff=np.abs(scan[:,4]-scan[:,2])
            assert np.array_equal(ok,ho) and np.array_equal(idx[ok],hi[ho])
            assert ok.sum()==len(qp)==len(set(idx[ok].tolist())) and int((~ok).sum())==1
            assert np.array_equal(idx[ok],np.arange(len(qp)))
            assert int(hdiff.max())<=2000000 and 90000000<=int(span.min())<=int(span.max())<=110000000
            rev={int(j):i for i,j in enumerate(idx) if ok[i]}
            assert eo.sum()==8220 and all(rev[int(ei[i])]-i==1 for i in np.flatnonzero(eo))
            tape=summary/'association.csv'
            with tape.open('w') as f:
                w=csv.writer(f);w.writerow(['scan_index','start_relative_ns','end_relative_ns','header_minus_start_ns','reference_row','delta_us','r3_end_reference_row','end_delta_us'])
                for i in range(len(scan)):
                    w.writerow([i,int(scan[i,2]-scan[0,2]),int(scan[i,3]-scan[0,2]),int(scan[i,4]-scan[i,2]),int(idx[i]) if ok[i] else -1,float((start[i]-qp[idx[i],0])*1e6) if ok[i] else '',int(ei[i]) if eo[i] else -1,float((end[i]-qp[ei[i],0])*1e6) if eo[i] else ''])
            result.update(timing_association_scan_start=True,actual_lidar_count=len(scan),reference_rows=len(qp),matched=int(ok.sum()),unmatched_scan_indices=np.flatnonzero(~ok).tolist(),unmatched_references=0,scan_header_mapping_equal=True,association_tolerance_us=tol*1e6,max_scan_start_delta_us=float(delta[ok].max()*1e6),max_header_delta_us=float(hd[ho].max()*1e6),header_start_max_error_ns=int(hdiff.max()),point_span_ns=[int(span.min()),int(span.max())],scan_start_minus_r3_end_index_shift_histogram={'1':int(eo.sum())},association_csv_sha256=digest(tape))
            save()
            xyz=ply(paths[S['map']]);origin=np.floor(xyz.min(axis=0)/100)*100
            tmp=t/'geometry.pcd';write_pcd(tmp,xyz-origin);assert digest(tmp)==c['map_sha256']
            ti=pose(Q['imu_to_lidar_translation_m']+Q['imu_to_lidar_quaternion_xyzw'])
            good=np.flatnonzero(eo);selected=[good[((2*j+1)*len(good))//(2*Q['query_samples'])] for j in range(Q['query_samples'])]
            cc={x['query_id']:x for x in c['queries']};ee={x['query_id']:x for x in e['reference']}
            rows=[]
            for rank,i in enumerate(selected):
                assert ok[i] and idx[i]+1==ei[i]
                mid=int(scan[i,0]);buf=db.execute('SELECT data FROM messages WHERE id=?',(mid,)).fetchone()[0]
                m=store.deserialize_cdr(buf,topic[0][1]);assert scaninfo(m)==tuple(int(x) for x in scan[i,2:5])
                points=np.column_stack([field(m,k,7,'<f4') for k in ('x','y','z')]);points=points[np.isfinite(points).all(1)]
                ident=hashlib.sha256(('E05-D07-opaque-v1/'+str(mid)+'/'+str(scan[i,3])).encode()).hexdigest()[:24]
                assert ident in cc and int(ee[ident]['rank'])==rank and int(ee[ident]['source_end_ns'])==int(scan[i,3])
                write_pcd(tmp,points);assert digest(tmp)==cc[ident]['sha256']
                assert len(points)==ee[ident]['finite_points']
                x,y=variant(qp[idx[i]],origin,ti);u,v=variant(qp[ei[i]],origin,ti)
                assert np.allclose(u,ee[ident]['reference_pose'],rtol=0,atol=1e-10)
                rows.append(dict(query_id=ident,rank=rank,scan_index=int(i),source_start_ns=str(scan[i,2]),source_end_ns=str(scan[i,3]),reference_row_start=int(idx[i]),reference_row_next=int(ei[i]),start_delta_us=float((start[i]-qp[idx[i],0])*1e6),end_to_next_delta_us=float((end[i]-qp[ei[i],0])*1e6),raw_points=int(m.width),finite_points=len(points),H_L_start=x,H_I_start=y,H_L_next=u,H_I_next=v))
            assert len(set(x['query_id'] for x in rows))==len(cc)==32
            ev=out/'evaluator';ev.mkdir()
            (ev/'index.json').write_text(json.dumps(dict(dataset='D07',consumer_index_sha256=Q['r3_consumer_index_sha256'],reference=rows,primary_hypothesis='H_L_start',alternative_hypotheses=['H_I_start','H_L_next','H_I_next'],next_semantics='R3 end-nearest next scan start, not exact end truth',scan_preparation='raw finite XYZ, no deskew',pose_frame_verified=False,independent_gt=False,diagnostic_only=True,formal_accuracy=False,promotion=False),indent=2)+'\n')
            result.update(geometry_witness_count=32,geometry_witness_map=True,candidate_fixture=True,consumer_index_sha256=Q['r3_consumer_index_sha256'],evaluator_index_sha256=digest(ev/'index.json'),r3_qualification_sha256=Q['r3_qualification_sha256'],raw_query_scan_uncompensated=True,primary_hypothesis='H_L_start')
            save()
    print('D07 R4 qualified scan-start associations; 32 exact R3 scans verified, reference frame and independence unresolved')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
