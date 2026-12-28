"""Sensor-only prefix gyro-bias diagnostic: same seed and raw post-seed transport."""
import hashlib,json,sqlite3,struct,sys
from pathlib import Path
import numpy as np

def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def header(b):
    assert b[:2]==b'\x00\x01'
    sec,nsec,ls=struct.unpack_from('<iII',b,4)
    assert 0<ls<1024 and nsec<1_000_000_000
    return sec*1_000_000_000+nsec,4+((12+ls+7)//8)*8

def main(ds,profile,runtime,out):
    assert profile in ('COLD','BIAS')
    m=json.loads((runtime/'manifest.json').read_text())
    assert m['dataset']==ds and sha(runtime/'tape.sqlite')==m['tape_sha256']
    seed={'D03':1787732221497510685,'D04':1694532829099839183}[ds]
    with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        start=int(db.execute("SELECT MIN(stamp_ns) FROM packets WHERE topic='/livox/lidar'").fetchone()[0])
        cutoff=db.execute("SELECT MIN(bag_ns) FROM packets WHERE topic='/livox/lidar' AND stamp_ns>=?",(seed,)).fetchone()[0]
        source=list(db.execute("SELECT stamp_ns,bag_ns,data FROM packets WHERE topic='/livox/imu' AND stamp_ns>=? ORDER BY stamp_ns LIMIT 50",(start,)))
    assert len(source)==50
    t=np.array([x[0] for x in source],dtype=np.int64); bag=np.array([x[1] for x in source],dtype=np.int64)
    assert np.all(np.diff(t)>0) and t[-1]<seed and max(bag)<cutoff
    v=[];h=hashlib.sha256()
    for stamp,b,buf in source:
        txt,offset=header(buf);assert txt==stamp
        h.update(struct.pack('<qq',stamp,b)+buf)
        v.append([*struct.unpack_from('<ddd',buf,offset+8*13),*struct.unpack_from('<ddd',buf,offset+8*25)])
    v=np.array(v);assert np.isfinite(v).all()
    gyro=v[:,:3];acc=v[:,3:];norm=np.linalg.norm(acc,axis=1)
    rms=float(np.sqrt(np.mean(np.sum(gyro**2,axis=1))));mean=float(norm.mean());std=float(norm.std())
    bias=gyro.mean(axis=0)
    # Predefined conservative proxy, not physical stationary truth or calibrated bias.
    qualified=rms<.05 and std/mean<.05 and (.9<mean<1.1 or 8.8<mean<10.8) and np.linalg.norm(bias)<.05
    result=dict(stage='E06-B2-E1-gyro-bias-only',dataset=ds,profile=profile,manifest_sha256=sha(runtime/'manifest.json'),
        tape_sha256=m['tape_sha256'],seed_stamp_ns=seed,source_count=50,first_stamp_ns=int(t[0]),last_stamp_ns=int(t[-1]),
        last_bag_ns=int(max(bag)),first_post_seed_cloud_bag_ns=cutoff,raw_sample_sha256=h.hexdigest(),gyro_rms_rad_s=rms,
        raw_acc_norm_mean=mean,raw_acc_norm_std=std,causal_prefix_bias_rad_s=bias.tolist(),qualified=bool(qualified),
        intervention='native initializer initial bg only' if profile=='BIAS' else 'native initializer unchanged',
        no_pose_or_map_or_reference_read=True,formal_accuracy=False,promotion=False)
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n')
    assert qualified,'prefix fails predeclared static-like gate; do not force bias'
    print(' '.join(format(float(x),'.17g') for x in bias))
if __name__=='__main__':main(sys.argv[1],sys.argv[2],Path(sys.argv[3]),Path(sys.argv[4]))
