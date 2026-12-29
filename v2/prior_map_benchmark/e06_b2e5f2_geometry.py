"""Evaluator-only scan/map geometric support, fixed 1 s samples; not registration or tuning."""
import csv,json,sqlite3,struct,sys
from pathlib import Path
from collections import defaultdict
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from e06_b2e5b_runtime import verify_runtime,sha
from e06_b2e3b_map import read_pcd
from e06_b2e5f1_diagnose import load
def xyz(ds,data,stamp):
    if ds=='D03':
        assert data[:2]==b'\x00\x01'
        sec,ns,ls=struct.unpack_from('<iII',data,4);assert sec*10**9+ns==stamp and 0<ls<1024
        h=4+((12+ls+7)//8)*8
        tb,n,_,count=struct.unpack_from('<QIII',data,h);assert tb==stamp and n==count and n>0 and 20*n-1<=len(data)-h-20<=20*n+4
        return np.ndarray(n,dtype=np.dtype([('dt','<u4'),('xyz','<f4',(3,)),('reflectivity','u1')]),buffer=data,offset=h+20,strides=(20,))['xyz']
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    m=deserialize_message(data,PointCloud2)
    assert m.header.frame_id=='livox_frame' and m.header.stamp.sec*10**9+m.header.stamp.nanosec==stamp
    assert not m.is_bigendian and m.height==1 and m.row_step==m.width*m.point_step
    f={v.name:v for v in m.fields};assert all(f[k].datatype==7 and f[k].count==1 for k in ('x','y','z'))
    a=np.frombuffer(m.data,dtype=np.dtype(dict(names=['x','y','z'],formats=['<f4']*3,offsets=[f[k].offset for k in ('x','y','z')],itemsize=m.point_step)),count=m.width)
    return np.column_stack((a['x'],a['y'],a['z']))
def main(ds,rt,ev,run,score,out):
    out.mkdir(parents=True,exist_ok=True);meta=verify_runtime(ds,rt)
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert sha(rt/f)==meta[k]
    m,ref,labels,epochs,poses,pred,status=load(ds,ev,run,score);assert meta['map_sha256']==m['map_sha256'] and sha(rt/'seed.json')==m['seed_sha256']
    # First native reference epoch in each one-second bucket, fixed independently of error.
    fixed={};origin=epochs[0]
    for t in epochs:fixed.setdefault((t-origin)//10**9,t)
    keep=set(fixed.values());tree=cKDTree(read_pcd(rt/'map.pcd'))
    records=[];buckets=defaultdict(list)
    with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        for stamp,data in db.execute('SELECT stamp_ns,data FROM packets WHERE topic=? ORDER BY seq',(meta['s1_cloud_topic'],)):
            if stamp not in keep:continue
            raw=xyz(ds,data,stamp);p=raw[np.isfinite(raw).all(axis=1)];r=np.linalg.norm(p,axis=1);p=p[(r>=.3)&(r<=80.)]
            assert len(p)>0
            p=p[np.linspace(0,len(p)-1,min(2048,len(p)),dtype=int)]
            rec=dict(stamp_ns=stamp,actual_points=len(raw),sample_points=len(p),native_class=labels[stamp]['class'])
            for name,value in [('reference',ref[stamp]),('native',poses.get(stamp)),('lio',pred.get(stamp))]:
                if value is None:continue
                pp=Rotation.from_quat(value[3:]).apply(p)+value[:3]
                dist=tree.query(pp,k=1,workers=1)[0]
                for x in (.2,.5,1.):rec[f'{name}_support_{x}']=float(np.mean(dist<=x))
                rec[f'{name}_median_m']=float(np.median(dist))
                buckets[(rec['native_class'],name)].append(rec[f'{name}_support_0.5'])
            records.append(rec)
    assert set(x['stamp_ns'] for x in records)==keep
    keys=sorted(set().union(*(r.keys() for r in records)))
    with (out/'support.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(records)
    result=dict(stage='E06-B2-E5-F2',dataset=ds,sampled_epochs=len(records),map_sha256=meta['map_sha256'],catalog_sha256=meta['catalog_sha256'],sample_policy='first reference epoch per elapsed second; finite 0.3-80m range; deterministic up to 2048 original points per scan',groups={c+':'+n:dict(n=len(v),support_p10_p50_p90=np.percentile(v,[10,50,90]).tolist()) for (c,n),v in buckets.items()},support_sha256=sha(out/'support.csv'),formal_accuracy=False,promotion=False,rank_allowed=False,qualification='rigid header pose only; no deskew, no registration, no point time correction; distance to prior discrete map points is support proxy, not true overlap/certainty; evaluation only, no runtime output')
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(ds,result)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
