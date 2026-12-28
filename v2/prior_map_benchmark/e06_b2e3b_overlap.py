"""Independent reference-conditioned geometric coverage audit; never used in native runtime."""
import csv,math,sqlite3,struct,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation,Slerp
from e06_b2e3b_map import STAGE,PROFILES,MANIFEST,read,write,sha,verify

THRESHOLDS=(.25,.5,1.)
KEYS=('025','050','100')
VOXEL=.30
MAX_SAMPLE=2048
MAX_BRACKET_NS=350_000_000
EXPECTED={'D03':1109,'D04':433}
def rows(p):
    with Path(p).open() as f:return list(csv.DictReader(f))

def custom(data,stamp):
    assert data[:2]==b'\x00\x01'
    sec,nsec,ls=struct.unpack_from('<iII',data,4);assert sec*10**9+nsec==stamp and 0<ls<1024
    assert data[16:16+ls-1].decode()=='livox_frame'
    h=4+((12+ls+7)//8)*8;tb,n,_,count=struct.unpack_from('<QIII',data,h)
    assert tb==stamp and n==count and n>0 and 20*n-1<=len(data)-h-20<=20*n+4
    a=np.ndarray(n,dtype=np.dtype([('dt','<u4'),('xyz','<f4',(3,)),('reflectivity','u1')]),buffer=data,offset=h+20,strides=(20,))
    return a['xyz'],a['dt']

def pc2(msg,stamp):
    assert int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)==stamp and msg.header.frame_id=='livox_frame'
    assert not msg.is_bigendian and msg.height==1 and msg.row_step==msg.width*msg.point_step
    fields={f.name:f for f in msg.fields}
    for k,d in [('x',7),('y',7),('z',7),('t',6)]:
        assert fields[k].datatype==d and fields[k].count==1 and 0<=fields[k].offset<=msg.point_step-4
    a=np.frombuffer(msg.data,dtype=np.dtype({'names':['x','y','z','t'],'formats':['<f4']*3+['<u4'],'offsets':[fields[k].offset for k in ('x','y','z','t')],'itemsize':msg.point_step}),count=msg.width)
    return np.column_stack((a['x'],a['y'],a['z'])),a['t']

def sample(xyz,dt):
    assert xyz.ndim==2 and xyz.shape[1]==3 and len(xyz)==len(dt) and len(dt)>0 and int(dt.max())<10**9
    valid=np.isfinite(xyz).all(1);idx=np.flatnonzero(valid)
    assert len(idx)>0
    p=xyz[idx].astype(np.float64);vox=np.floor(p/VOXEL).astype(np.int64)
    # Preserve actual point + acquisition offset; first original point in each occupied voxel.
    _,iv=np.unique(vox,axis=0,return_index=True);iv=np.sort(iv)
    if len(iv)>MAX_SAMPLE:iv=iv[(np.arange(MAX_SAMPLE,dtype=np.int64)*len(iv))//MAX_SAMPLE]
    ids=idx[iv];return xyz[ids].astype(np.float64),dt[ids].astype(np.int64),int(valid.sum())

class Ref:
    def __init__(self,t,p):
        self.t=np.asarray(t,dtype=np.int64);self.p=np.asarray(p,dtype=np.float64);assert len(self.t)>1 and np.all(np.diff(self.t)>0)
        assert self.p.shape==(len(self.t),7) and np.isfinite(self.p).all() and np.all(np.abs(np.linalg.norm(self.p[:,3:],axis=1)-1)<1e-3)
        self.origin=int(self.t[0]);self.sec=(self.t-self.origin)*1e-9;self.slerp=Slerp(self.sec,Rotation.from_quat(self.p[:,3:]))
    def apply_rigid(self,t,xyz):
        i=int(np.searchsorted(self.t,t));assert i<len(self.t) and self.t[i]==t
        return Rotation.from_quat(self.p[i,3:]).apply(xyz)+self.p[i,:3]
    def apply_interpolated(self,t,xyz,dt):
        query=t+dt;j=np.clip(np.searchsorted(self.t,query),1,len(self.t)-1)
        lo,hi=self.t[j-1],self.t[j]
        valid=(query>=self.t[0])&(query<=self.t[-1])&((hi-lo<=MAX_BRACKET_NS)|(query==hi)|(query==lo))
        if not valid.any():return np.zeros((0,3),dtype=np.float64),valid
        q=(query[valid]-self.origin)*1e-9
        # No extrapolation, fixed linear translation plus quaternion Slerp in map frame.
        pos=np.column_stack([np.interp(q,self.sec,self.p[:,i]) for i in range(3)])
        return self.slerp(q).apply(xyz[valid])+pos,valid

def support(trees,xyz):
    out={};previous=None
    for profile in PROFILES:
        if len(xyz):
            d,_=trees[profile].query(xyz,k=1,distance_upper_bound=1.00000001,workers=2)
            counts=[int(np.sum(d<=r)) for r in THRESHOLDS]
        else:counts=[0,0,0]
        if previous is not None:assert all(a<=b for a,b in zip(counts,previous)),(profile,counts,previous)
        previous=counts;out[profile]=counts
    return out

def aggregate(rr,base):
    assert len(rr)==len(base) and all(a['stamp_ns']==b['stamp_ns'] and a['points_evaluated']==b['points_evaluated'] for a,b in zip(rr,base))
    n=sum(x['points_evaluated'] for x in rr);sam=sum(x['sampled_points'] for x in rr)
    r=dict(expected_frames=len(rr),frames_with_points=sum(x['points_evaluated']>0 for x in rr),sampled_points=sam,evaluated_points=n,
           evaluated_fraction=n/sam if sam else None,thresholds={})
    for key in KEYS:
        count=sum(x['hit_'+key] for x in rr);full=sum(x['hit_'+key] for x in base)
        f=[x['hit_'+key]/x['points_evaluated'] for x in rr if x['points_evaluated']]
        full_rel=[x['hit_'+key]/y['hit_'+key] for x,y in zip(rr,base) if y['hit_'+key]>0]
        r['thresholds'][key]=dict(supported_points=count,point_support=count/n if n else None,
                    relative_full_supported=count/full if full else None,
                    frame_support_p0_p10_p50_p90_p100=np.percentile(f,[0,10,50,90,100]).tolist() if f else None,
                    frame_relative_full_p10_p50_p90=np.percentile(full_rel,[10,50,90]).tolist() if full_rel else None,
                    frame_support_lt_025=sum(v<.25 for v in f),frame_support_lt_050=sum(v<.50 for v in f))
    return r

def main(ds,runtime,evaluator,variants,out):
    out.mkdir(parents=True,exist_ok=True)
    assert {x.name for x in runtime.iterdir()}=={'manifest.json','map.pcd','seed.json','tape.sqlite'}
    assert sha(runtime/'manifest.json')==sha(evaluator/'manifest.json')==MANIFEST[ds]
    m=read(runtime/'manifest.json');s=read(runtime/'seed.json')
    assert m['reference_pose_frame_hypothesis']=='T_map_lidar, no alignment'
    assert sha(runtime/'tape.sqlite')==m['tape_sha256'] and sha(evaluator/'reference.csv')==m['reference_sha256'] and sha(evaluator/'clouds.csv')==m['clouds_sha256']
    receipt,maps=verify(ds,runtime/'map.pcd',runtime/'seed.json',runtime/'manifest.json',variants)
    trees={k:cKDTree(v) for k,v in maps.items()}
    ref_rows=rows(evaluator/'reference.csv');assert len(ref_rows)==m['reference_rows']
    times=[int(x['stamp_ns']) for x in ref_rows];poses=[[float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')] for x in ref_rows]
    ref=Ref(times,poses);seed=int(s['stamp_ns']);orig=rows(evaluator/'clouds.csv');clouds={int(x['stamp_ns']):int(x['bag_ns']) for x in orig};assert len(clouds)==len(orig)==m['counts'][m['s1_cloud_topic']]
    expected=sorted(t for t in times if t>=seed and t in clouds)
    assert expected[0]==seed and len(expected)==EXPECTED[ds]
    expected_set=set(expected);observed=[];results={}
    modes=('HEADER_RIGID','POINT_TIME_INTERPOLATED')
    for q in modes:
        for k in PROFILES:results[q,k]=[]
    if ds=='D04':
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import PointCloud2
    with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        for t,bag,data in db.execute('SELECT stamp_ns,bag_ns,data FROM packets WHERE topic=? AND stamp_ns>=? ORDER BY seq',(m['s1_cloud_topic'],seed)):
            assert clouds[t]==bag
            if t not in expected_set:continue
            xyz,dt=custom(data,t) if ds=='D03' else pc2(deserialize_message(data,PointCloud2),t)
            sampled,offset,nvalid=sample(xyz,dt);observed.append(t)
            rigid=ref.apply_rigid(t,sampled);interp,valid=ref.apply_interpolated(t,sampled,offset)
            for q,pts in zip(modes,(rigid,interp)):
                hits=support(trees,pts)
                for k in PROFILES:
                    results[q,k].append(dict(stamp_ns=t,bag_ns=bag,seed_epoch=int(t==seed),source_points=len(xyz),finite_points=nvalid,sampled_points=len(sampled),points_evaluated=len(pts),
                        mask_profile=k,reference_mode=q,**{'hit_'+key:n for key,n in zip(KEYS,hits[k])}))
    assert sorted(observed)==expected and len(observed)==len(set(observed))
    for k in results:results[k].sort(key=lambda x:x['stamp_ns'])
    with (out/'per-scan-coverage.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(results[modes[0],PROFILES[0]][0]));w.writeheader()
        for r in results.values():w.writerows(r)
    result=dict(stage=STAGE,dataset=ds,expected_inclusive=len(expected),postseed_expected=len(expected)-1,source_manifest_sha256=sha(runtime/'manifest.json'),
                reference_sha256=m['reference_sha256'],source_seed_sha256=m['seed_sha256'],map_profiles_sha256=sha(variants/'map-profiles.json'),
                map_profiles=receipt['profiles'],thresholds_m=list(THRESHOLDS),sample_voxel_m=VOXEL,max_points_per_frame=MAX_SAMPLE,max_reference_bracket_ns=MAX_BRACKET_NS,
                per_scan_coverage_sha256=sha(out/'per-scan-coverage.csv'),modes={},reference_semantics=m['reference_pose_frame_hypothesis'],formal_accuracy=False,promotion=False,
                qualification='reference-conditioned nearest-point geometric support proxy, not visibility-ground-truth overlap; original prior map/reference frame hypothesis, no alignment, no algorithm pose; full/subset profiles generated with no reference trajectory')
    for q in modes:
        base=results[q,'FULL'];result['modes'][q]={}
        for k in PROFILES:
            rr=results[q,k]
            result['modes'][q][k]=dict(seed=aggregate(rr[:1],base[:1]),postseed=aggregate(rr[1:],base[1:]))
    write(out/'result.json',result)
    print(ds,{k:result['modes']['HEADER_RIGID'][k]['postseed']['thresholds']['050']['point_support'] for k in PROFILES})

if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
