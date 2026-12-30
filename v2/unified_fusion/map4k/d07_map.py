"""Map-source-only intake and deterministic local-frame transform.
Never download query reference or query sensor data in this job."""
import csv,json,os,sys
from pathlib import Path
import numpy as np
from plyfile import PlyData
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4i'))
import d07 as d
def pcd(path,x):
    q=np.asarray(x,dtype='<f4');assert np.isfinite(q).all()
    hdr=f'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(q)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(q)}\nDATA binary\n'
    with path.open('wb') as f:f.write(hdr.encode());f.write(q.tobytes())
    return float(np.max(abs(q.astype(float)-x)))
def main(private,out):
    out.mkdir(parents=True,exist_ok=True);private.mkdir(mode=0o700,parents=True)
    lock=d.read(U/'map4i/D07_SOURCE_LOCK.json');want=(f'maps/{d.M}.ply',f'poses/{d.M}.csv')
    files=[x for x in lock['files'] if x['path'] in want];assert len(files)==2
    source=d.read(d.MAG/'expansion-lock.json')['source']
    paths=d.acquire(source,files,private/'download',os.environ.pop('RCLONE_SECRET'),lambda x:d.write(out/'verified-map-source-locks.json',x))
    assert set(paths)==set(want)
    v=PlyData.read(paths[want[0]])['vertex'].data
    x=np.column_stack([v[k] for k in 'xyz']).astype(float);assert len(x)==1804373 and np.isfinite(x).all()
    origin=np.floor(x.min(0)/100)*100;local=x-origin
    # 0.10 m deterministic map-only voxel, one original point per occupied cell.
    # Translate before float32 to avoid UTM-scale quantization.
    _,idx=np.unique(np.floor(local/.10).astype(np.int64),axis=0,return_index=True);local=local[np.sort(idx)]
    e=pcd(out/'map.pcd',local);assert e<.0001
    a=np.array([[float(r[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for r in csv.DictReader(paths[want[1]].open())])
    assert len(a)>100 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    a[:,1:4]-=origin
    # Fixed map-session start vicinity, not query-derived seed; not an arbitrary
    # global search. Use first 20 s at 2 s spacing; retain exact map source poses.
    times=a[0,0]+np.arange(0,21,2);idx=[int(np.argmin(abs(a[:,0]-t))) for t in times]
    assert len(set(idx))==len(idx)
    seeds=[dict(source_row=i,elapsed_s=float(a[i,0]-a[0,0]),pose_xyzw=a[i,1:].tolist()) for i in idx]
    d.write(out/'map-source-seeds.json',seeds)
    r=dict(stage='Map-4K-D07-map-only',query=d.Q,map_source=d.M,map_source_sha256=d.sha(paths[want[0]]),map_source_poses_sha256=d.sha(paths[want[1]]),
        map_pcd_sha256=d.sha(out/'map.pcd'),seed_roster_sha256=d.sha(out/'map-source-seeds.json'),source_vertices=len(x),local_vertices=len(local),voxel_m=.10,
        origin_in_nominal_map=origin.tolist(),local_bounds_min=local.min(0).tolist(),local_bounds_max=local.max(0).tolist(),local_float32_roundtrip_max_m=e,
        map_source_seed_policy='map-session first 20 s every 2 s, approximate start-vicinity hypothesis only',no_query_reference=True,no_query_sensor_data=True,
        pose_frame_certified=False,crs_certified=False,formal_accuracy=False,promotion=False)
    d.write(out/'map-report.json',r);print(json.dumps(r,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
