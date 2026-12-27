"""D07 R2: verify one-to-one scan-end association, not ordinal-count matching."""
from pathlib import Path
import sys,os,json,hashlib,sqlite3,tempfile,shutil,subprocess,time
import numpy as np
from prepare import HERE,read,digest
from e05_mag4d import S,read_pose,ply,md5
from controlled import write_pcd
Q=read(HERE/'e05-d07-r2.json')
def match(end,ref,tol):
    # One-to-one nearest association in source measurement time, never bag record time.
    ids=np.searchsorted(ref,end)
    lo=np.clip(ids-1,0,len(ref)-1);hi=np.clip(ids,0,len(ref)-1)
    idx=np.where(abs(ref[lo]-end)<=abs(ref[hi]-end),lo,hi)
    delta=abs(ref[idx]-end);valid=delta<=tol
    return idx,delta,valid
def field(m,key,typ,dt):
    f=next(f for f in m.fields if f.name==key)
    assert f.datatype==typ and f.count==1 and f.offset+np.dtype(dt).itemsize<=m.point_step
    return np.ndarray((int(m.width),),dtype=dt,buffer=m.data,offset=int(f.offset),strides=(int(m.point_step),))
def scaninfo(m):
    assert (m.height,m.is_bigendian,m.point_step)==(1,False,26) and m.width>100 and len(m.data)==m.row_step==m.width*m.point_step
    t=field(m,'timestamp',8,'<f8');assert np.isfinite(t).all()
    lo,hi=int(t.min()),int(t.max())
    h=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
    return lo,hi,h
def mutual(scan,ref,tol):
    idx,d,ok=match(scan,ref,tol)
    back,bd,bok=match(ref,scan,tol)
    ok=ok & bok[idx] & (back[idx]==np.arange(len(scan)))
    return idx,d,ok
def main(provider,out,request=None):
    Q=read(request) if request else read(HERE/'e05-d07-r2.json')
    r3=Q['stage']=='E05-A-D07-R3'
    from rosbags.typesys import Stores,get_typestore
    store=get_typestore(Stores.ROS2_JAZZY)
    sys.path.insert(0,str(provider/'v2/data/plugins'))
    import gdrive
    assert digest(Path(gdrive.__file__))==Q['provider_code_sha256']
    out.mkdir(parents=True,exist_ok=True);summary=out/'evidence';summary.mkdir()
    result=dict(stage=Q['stage'],registration_ready=False,source_access=False,full_query_bag_downloaded=False,pose_frame_verified=False,
                independent_gt=False,formal_accuracy=False,promotion=False,files=[])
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
            # Source measurement ordering, explicit checks against original message order.
            inc=bool((np.diff(scan[:,3])>0).all())
            assert inc
            ends=scan[:,3].astype(np.float64)*1e-9
            idx,delta,ok=match(ends,qp[:,0],Q['association_tolerance_s'])
            unique=len(set(idx[ok].tolist()));miss=int((~ok).sum());mr=len(qp)-unique
            st=np.abs(scan[:,2]-scan[:,4]);span=scan[:,3]-scan[:,2]
            timing=(unique==int(ok.sum())==len(qp) and miss==Q['expected_unmatched_scan_count'] and mr==0 and int(st.max())<=2000000 and int(span.min())>=90000000 and int(span.max())<=110000000)
            result.update(timing_qualified=bool(timing),actual_lidar_count=len(scan),reference_rows=len(qp),matched=int(ok.sum()),unique_reference_matches=unique,
                unmatched_scans=miss,unmatched_references=mr,unmatched_scan_indices=np.flatnonzero(~ok).tolist(),
                nearest_delta_s=[float(np.percentile(delta,p)) for p in (50,95,99,100)],matched_max_delta_s=float(delta[ok].max()) if ok.any() else None,
                header_start_max_error_ns=int(st.max()),point_span_ns=[int(span.min()),int(span.max())],reference_count_mismatch_handled_by_association=True,
                original_scan_end_order_monotonic=inc,point_time='float64 epoch ns',reference_time='raw CSV seconds matched to point scan_end')
            save()
            if r3:
                metrics={}
                for label,tt in [('scan_start',scan[:,2].astype(np.float64)*1e-9),('scan_end',ends),('header',scan[:,4].astype(np.float64)*1e-9)]:
                    vv=[]
                    for tol in Q['diagnostic_tolerances_s']:
                        ii,dd,oo=mutual(tt,qp[:,0],tol)
                        signed=(tt[oo]-qp[ii[oo],0])*1e3
                        vv.append(dict(tolerance_ms=tol*1e3,matched=int(oo.sum()),unmatched_scans=len(tt)-int(oo.sum()),
                            unmatched_references=len(qp)-int(oo.sum()),signed_offset_ms_quantiles=[float(np.percentile(signed,p)) for p in (0,1,50,95,99,100)] if len(signed) else None))
                    metrics[label]=vv
                tol=Q['candidate_tolerance_s']
                st_idx,st_delta,st_ok=mutual(scan[:,2].astype(float)*1e-9,qp[:,0],tol)
                idx,delta,ok=mutual(ends,qp[:,0],tol)
                reverse_s={int(j):i for i,j in enumerate(st_idx) if st_ok[i]}
                reverse_e={int(j):i for i,j in enumerate(idx) if ok[i]}
                common=set(reverse_s)&set(reverse_e)
                offsets=[reverse_s[j]-reverse_e[j] for j in common]
                result.update(diagnostic_tolerance_curve=metrics,diagnostic_candidate_tolerance_ms=tol*1e3,
                    diagnostic_end_matches=int(ok.sum()),diagnostic_end_unmatched_scan_indices=np.flatnonzero(~ok).tolist(),
                    diagnostic_unmatched_reference_indices=sorted(set(range(len(qp)))-set(idx[ok].tolist())),
                    diagnostic_common_start_end_references=len(common),
                    scan_start_minus_end_index_shift_histogram={str(key):offsets.count(key) for key in sorted(set(offsets))},
                    strict_timing_qualification_unchanged=True,diagnostic_only=True)
                save()
                if int(ok.sum())<Q['candidate_min_ref_fraction']*len(qp) or int(st.max())>2000000 or int(span.min())<90000000 or int(span.max())>110000000:
                    print('D07 diagnostic candidate blocked; evidence only');return
            elif not timing:
                print('D07 scan-end qualification blocked; evidence only');return
            # Store only derived geometry; reference dataset frame remains unqualified.
            consumer=out/'consumer';evaluator=out/'evaluator';(consumer/'queries').mkdir(parents=True);evaluator.mkdir()
            xyz=ply(paths[S['map']]);origin=np.floor(xyz.min(axis=0)/100)*100;xyz=xyz-origin
            write_pcd(consumer/'map.pcd',xyz)
            good=np.flatnonzero(ok);selected=[good[((2*j+1)*len(good))//(2*Q['query_samples'])] for j in range(Q['query_samples'])]
            a=[];b=[]
            for rank,i in enumerate(selected):
                mid=int(scan[i,0]);buf=db.execute('SELECT data FROM messages WHERE id=?',(mid,)).fetchone()[0]
                m=store.deserialize_cdr(buf,topic[0][1]);assert scaninfo(m)==tuple(int(x) for x in scan[i,2:5])
                points=np.column_stack([field(m,k,7,'<f4') for k in ('x','y','z')]);finite=np.isfinite(points).all(1)
                points=points[finite];assert len(points)>=250
                ident=hashlib.sha256(('E05-D07-opaque-v1/'+str(mid)+'/'+str(scan[i,3])).encode()).hexdigest()[:24]
                path='queries/'+ident+'.pcd';write_pcd(consumer/path,points)
                a.append(dict(query_id=ident,file=path,sha256=digest(consumer/path)))
                v=qp[idx[i]].copy();v[1:4]-=origin
                b.append(dict(query_id=ident,rank=rank,source_end_ns=str(scan[i,3]),reference_pose=v[1:].tolist(),raw_points=int(m.width),finite_points=len(points),delta_s=float(delta[i])))
            a.sort(key=lambda p:p['query_id']);b.sort(key=lambda p:p['query_id'])
            (consumer/'index.json').write_text(json.dumps(dict(dataset='D07',map='map.pcd',map_sha256=digest(consumer/'map.pcd'),queries=a,
                query_count=len(a),scan_preparation='raw finite XYZ, no deskew',diagnostic_only=r3,promotion=False,formal_accuracy=False),indent=2)+'\n')
            (evaluator/'index.json').write_text(json.dumps(dict(dataset='D07',consumer_index_sha256=digest(consumer/'index.json'),reference=b,
                reference_pose_frame_unresolved=True,reference_independence_unverified=True,diagnostic_only=r3,map_origin_policy='map minimum floor 100m',formal_accuracy=False,promotion=False),indent=2)+'\n')
            result.update(candidate_fixture=True,query_samples=len(a),consumer_index_sha256=digest(consumer/'index.json'),evaluator_index_sha256=digest(evaluator/'index.json'),
                          raw_query_scan_uncompensated=True,diagnostic_only=r3)
            save()
    print('D07 derived candidate only; strict timing, pose frame and map independence status in receipt')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
