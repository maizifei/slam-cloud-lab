"""Source-map-only deterministic representation ablation. No query pose or scan."""
import os,sys
from pathlib import Path
import numpy as np
from plyfile import PlyData
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4k'))
from d07_map import d,pcd
def main(private,baseline,out):
    out.mkdir(parents=True);private.mkdir(mode=0o700,parents=True)
    lock=d.read(U/'map4i/D07_SOURCE_LOCK.json');want=f'maps/{d.M}.ply'
    files=[x for x in lock['files'] if x['path']==want];assert len(files)==1
    source=d.read(d.MAG/'expansion-lock.json')['source']
    paths=d.acquire(source,files,private/'download',os.environ.pop('RCLONE_SECRET'),lambda x:d.write(out/'verified-map-source-locks.json',x))
    assert set(paths)=={want}
    b=d.read(baseline/'map-report.json');assert b['map_pcd_sha256']==d.sha(baseline/'map.pcd') and d.sha(paths[want])==b['map_source_sha256']
    v=PlyData.read(paths[want])['vertex'].data;raw=np.column_stack([v[k] for k in 'xyz']).astype(float)
    assert len(raw)==b['source_vertices']==1804373 and np.isfinite(raw).all()
    origin=np.floor(raw.min(0)/100)*100;assert origin.tolist()==b['origin_in_nominal_map'];local=raw-origin
    def voxel(v):
        _,idx=np.unique(np.floor(local/v).astype(np.int64),axis=0,return_index=True)
        return local[np.sort(idx)]
    check=out/'baseline-check.pcd';e=pcd(check,voxel(.1));assert e<.0001 and d.sha(check)==b['map_pcd_sha256'];check.unlink()
    results={}
    for name,voxel_m,pts in [('v05',.05,voxel(.05)),('raw',None,local)]:
        o=out/name;o.mkdir();e=pcd(o/'map.pcd',pts);assert e<.0001
        r=dict(stage='Map-4M-D07-map-representation',dataset='D07',representation=name,query=d.Q,map_source=d.M,map_source_sha256=b['map_source_sha256'],
            baseline_map_sha256=b['map_pcd_sha256'],baseline_v10_rebuild_exact=True,map_pcd_sha256=d.sha(o/'map.pcd'),source_vertices=len(raw),local_vertices=len(pts),voxel_m=voxel_m,
            origin_in_nominal_map=origin.tolist(),local_bounds_min=pts.min(0).tolist(),local_bounds_max=pts.max(0).tolist(),local_float32_roundtrip_max_m=e,
            same_map_session=True,no_query_reference=True,no_query_sensor_data=True,formal_accuracy=False,promotion=False)
        d.write(o/'map-report.json',r);results[name]=r
    d.write(out/'report.json',results);print(results)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
