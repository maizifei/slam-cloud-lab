"""Bounded startup-only gravity-preserving map seed search. No reference input."""
import argparse,itertools,json,math,time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from support import pcd,voxel
from native import read,write,require,digest
REQ=Path(__file__).with_name('a2b2a-request.json')
def rz(deg):
    return Rotation.from_euler('z',deg,degrees=True)
def distinct(a,b,r):
    return math.dist(a[:3],b[:3])>=r['min_distinct_translation_m'] or abs(a[3]-b[3])>=r['min_distinct_yaw_deg']
def evaluate(tree,xyz,prior,local_yaw,offset):
    x=rz(prior[5]+offset[3]-local_yaw).apply(xyz)+np.asarray(prior[:3])+offset[:3]
    d=tree.query(x,k=1,workers=1)[0]
    return tuple(float(v) for v in (np.mean(d<=.5),np.mean(d<=.25),np.mean(np.minimum(d,1.5))))
def grid(g):
    return itertools.product(g['xy_m'],g['xy_m'],g['z_m'],g['yaw_deg'])
def solve(tree,xyz,prior,local_yaw,r):
    require(len(xyz)>=50 and np.isfinite(xyz).all(),'startup cloud')
    cache={}
    def score(o):
        if o not in cache:cache[o]=evaluate(tree,xyz,prior,local_yaw,o)
        return cache[o]
    def order(o):
        a,b,c=score(o);return (-a,-b,c,math.dist(o[:3],(0,0,0)),abs(o[3]),o)
    coarse=sorted(grid(r['coarse_grid']),key=order);basins=[]
    for o in coarse:
        if all(distinct(o,p,r) for p in basins):basins.append(o)
        if len(basins)==r['refine_basins']:break
    # Reﬁnement never exceeds the original locked prior search bounds.
    for b in basins:
        for f in grid(r['fine_grid']):
            o=tuple(x+y for x,y in zip(b,f))
            if all(abs(x)<=limit for x,limit in zip(o,(2,2,1,15))):score(o)
    ranked=sorted(cache,key=order);best=ranked[0];second=next((o for o in ranked[1:] if distinct(o,best,r)),None)
    def row(o):
        if o is None:return None
        a,b,c=score(o);return dict(offset=list(o),support_0p5=a,support_0p25=b,clipped_mean_distance=c)
    winner=row(best);runner_up=row(second)
    margin=None if second is None else winner['support_0p5']-runner_up['support_0p5']
    return dict(best=winner,distinct_runner_up=runner_up,distinct_margin=margin,candidates_evaluated=len(cache),coarse_candidates=len(coarse),coarse_basins=[row(o) for o in basins],prior_score=row((0,0,0,0)),top_five=[row(o) for o in ranked[:5]],startup_screen_pass=bool(margin is not None and winner['support_0p5']>=r['min_startup_support'] and margin>=r['min_distinct_margin']))
def execute(map_path,packets,seed,out,r):
    start=time.monotonic()
    prior=list(map(float,seed.read_text().split()))
    require(len(prior)==6 and prior[3:5]==[0.,0.] and all(map(math.isfinite,prior)),'yaw-only prior required')
    rows=[l.split() for l in (packets/'packets.txt').read_text().splitlines()]
    n=r['startup_packets'];require(len(rows)>n and n==5,'startup split')
    first=list(map(float,rows[0][2:]));first_pos=np.asarray(first[:3]);local_yaw=Rotation.from_quat(first[3:]).as_matrix()
    local_yaw=math.degrees(math.atan2(local_yaw[1,0],local_yaw[0,0]))
    # Merge only the first N scans in the local LIO coordinate frame. Retain the
    # first IMU position as translation origin; no historical trajectory access.
    clouds=[]
    for row in rows[:n]:
        name,stamp,*v=row;v=list(map(float,v))
        require(Path(name).name==name and len(v)==7,'packet')
        clouds.append(Rotation.from_quat(v[3:]).apply(pcd(packets/name))+np.asarray(v[:3])-first_pos)
    xyz=voxel(np.concatenate(clouds),r['source_voxel_m'])
    tree=cKDTree(voxel(pcd(map_path),r['target_voxel_m']))
    result=solve(tree,xyz,prior,local_yaw,r)
    offset=result['best']['offset'];selected=[prior[i]+offset[i] for i in range(3)]+[0.,0.,prior[5]+offset[3]]
    out.mkdir(parents=True,exist_ok=True)
    (out/'search-seed.txt').write_text(' '.join(map(str,selected))+'\n')
    result.update(startup_stamps_ns=[int(row[1]) for row in rows[:n]],startup_voxel_points=len(xyz),seed_sha256=digest(out/'search-seed.txt'),map_sha256=digest(map_path),packet_manifest_sha256=digest(packets/'packets.txt'),original_seed_sha256=digest(seed),wall_s=time.monotonic()-start,scope='bounded offline initialization proposal only; no map observation, no historical trajectory, no truth')
    write(out/'seed-search.json',result)
def main():
    p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True);p.add_argument('--packets',type=Path,required=True);p.add_argument('--seed',type=Path,required=True);p.add_argument('--out',type=Path,required=True);x=p.parse_args()
    execute(x.map,x.packets,x.seed,x.out,read(REQ))
if __name__=='__main__':main()
