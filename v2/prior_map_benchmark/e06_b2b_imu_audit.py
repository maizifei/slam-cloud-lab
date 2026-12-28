"""Raw CDR startup audit; no seed/map/reference access and no tuning based on ground truth."""
import json,sqlite3,struct,sys
from pathlib import Path
import numpy as np
from controlled import head
from e06_tape import sha
from prepare import read
def main(ds,runtime,lio,mp,out):
    assert {p.name for p in runtime.iterdir()}=={'tape.sqlite','manifest.json'}
    m=read(runtime/'manifest.json')
    assert m['dataset']==ds and sha(runtime/'tape.sqlite')==m['tape_sha256']
    a,b=read(lio/'receipt.json'),read(mp/'receipt.json')
    assert a['dataset']==b['dataset']==ds and a['manifest_sha256']==b['manifest_sha256']==sha(runtime/'manifest.json')
    assert a['stream_sha256']==b['stream_sha256'] and a['counts']==b['counts']
    with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        rows=[]
        for t,buf in db.execute("SELECT stamp_ns,data FROM packets WHERE topic='/livox/imu' ORDER BY stamp_ns"):
            stamp,h=head(buf);assert stamp==t
            rows.append((t,*struct.unpack_from('<ddd',buf,h+8*13),*struct.unpack_from('<ddd',buf,h+8*25)))
        ts=np.array([r[0] for r in rows],dtype=np.int64);v=np.array([r[1:] for r in rows]);assert np.isfinite(v).all() and np.all(np.diff(ts)>0)
        pc_topic='/livox/lidar' if ds=='D03' else '/livox/points'
        scans=list(db.execute('SELECT stamp_ns,bag_ns FROM packets WHERE topic=? AND stamp_ns>=? ORDER BY bag_ns',(pc_topic,a['seed_stamp_ns'])))
        start=int(db.execute("SELECT MIN(stamp_ns) FROM packets WHERE topic='/livox/lidar'").fetchone()[0])
    def stats(x):
        if not len(x):return {'n':0}
        gyro=x[:,:3];acc=x[:,3:];gn=np.linalg.norm(gyro,axis=1);an=np.linalg.norm(acc,axis=1)
        return dict(n=len(x),raw_acc_mean=acc.mean(axis=0).tolist(),raw_acc_mean_norm=float(np.linalg.norm(acc.mean(axis=0))),raw_acc_norm_mean=float(an.mean()),raw_acc_norm_std=float(an.std()),gyro_mean_rad_s=gyro.mean(axis=0).tolist(),gyro_rms_rad_s=float(np.sqrt(np.mean(gn**2))),gyro_norm_p95_rad_s=float(np.percentile(gn,95)),acc_axis_std=acc.std(axis=0).tolist())
    windows={}
    for label,stamp in [('clip_start',start),('paired_start',a['start_custom_stamp_ns'])]:
        windows[label]={str(dt):stats(v[(ts>=stamp)&(ts<stamp+int(dt*1e9))]) for dt in [.25,.5,1,2,4]}
        i=int(np.searchsorted(ts,stamp));windows[label]['first_50_samples']=stats(v[i:i+50])
    # Predeclared diagnostic static-like gate, not proof of physical stationarity.
    # Normalize raw acceleration by robust median solely for the window gate; no runtime alteration.
    an=np.linalg.norm(v[:,3:],axis=1);scale=float(np.median(an));eligible=[]
    for t in range(start,int(ts[-1])-500_000_000,100_000_000):
        i,j=np.searchsorted(ts,[t,t+500_000_000]);x=v[i:j]
        if len(x)<80 or scale<=0:continue
        gg=np.linalg.norm(x[:,:3],axis=1);aa=an[i:j]/scale
        if np.sqrt(np.mean(gg**2))<.15 and abs(np.mean(aa)-1)<.10 and aa.std()<.08:
            eligible.append(t)
    def traj(folder):
        rr=[json.loads(l) for l in (folder/'imu-odom.jsonl').read_text().splitlines()]
        rr=[r for r in rr if r['pose'] is not None and r['frame']=='world']
        if not rr:return {'count':0}
        p=np.array([r['pose'][:3] for r in rr]);d=np.linalg.norm(p-p[0],axis=1)
        return dict(count=len(rr),final_displacement_m=float(d[-1]),max_displacement_m=float(d.max()),first_stamp_ns=rr[0]['stamp_ns'],last_stamp_ns=rr[-1]['stamp_ns'],first_over_10m_ns=next((r['stamp_ns'] for r,x in zip(rr,d) if x>10),None),first_over_100m_ns=next((r['stamp_ns'] for r,x in zip(rr,d) if x>100),None))
    # Offline availability audit of the frozen LIO-only run. This is not a coupled
    # localization replay. Use only outputs already delivered at each original bag arrival,
    # and whose native source time is never later than the query scan header.
    import bisect
    rr=[json.loads(l) for l in (lio/'imu-odom.jsonl').read_text().splitlines()]
    rr=sorted((r for r in rr if r['pose'] is not None and r['frame']=='world'),key=lambda r:r['recv_mono_ns'])
    keys=[];i=0;ages=[];miss=0
    for t,bag in scans:
        deadline=a['schedule_mono_ns']+bag-a['first_bag_ns']
        while i<len(rr) and rr[i]['recv_mono_ns']<=deadline:
            bisect.insort(keys,rr[i]['stamp_ns']);i+=1
        j=bisect.bisect_right(keys,t)
        if j:ages.append((t-keys[j-1])/1e6)
        else:miss+=1
    availability=dict(queries=len(scans),prior_pose_available=len(ages),no_prior_pose=miss,age_ms_p50_p95_p99=np.percentile(ages,[50,95,99]).tolist() if ages else None,within_100ms=sum(x<=100 for x in ages),policy='frozen S3 LIO run, no source future or delivery future, relative bag schedule only, not S1 actual TF prediction')
    result=dict(stage='E06-B2-B-IMU-audit',dataset=ds,formal_accuracy=False,promotion=False,no_runtime_pose_updates=True,manifest_sha256=sha(runtime/'manifest.json'),start_windows=windows,static_like_gate='0.5s >=80 samples, gyro RMS <0.15 rad/s, norm mean within 10% of clip median, norm std <8%, 0.1s stride; exploratory not truth',raw_acc_norm_median=scale,causal_lio_availability=availability,static_like_window_count=len(eligible),first_static_like_start_ns=eligible[0] if eligible else None,first_static_like_after_seed_ns=next((t for t in eligible if t>=a['start_custom_stamp_ns']),None),lio=traj(lio),map=traj(mp),assumption='first 50 raw samples approximate native 50-sample minimum; synchronization batches may accumulate more')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n');print(result)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
