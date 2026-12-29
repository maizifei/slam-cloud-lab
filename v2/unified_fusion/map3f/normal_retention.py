"""Freeze and replay the map-only 26% normal-priority candidate, no scheduler."""
import json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3e'))
from coverage_geometry import FULL,BUDGET,balanced,read_pcd,pcd_bytes,sha,digest,tile_rows
from patch_preflight import select,GuardModels,cells
CASE='normal-priority-26'
def crop(path):
    assert sha(path)==FULL;names,a=read_pcd(path)
    full=GuardModels(path);b=balanced(a,BUDGET['balanced-26'])
    keep=select(a,b,full.base.ok)[CASE];sel=a[keep];raw=pcd_bytes(names,sel)
    tiles=tile_rows(a);u,inv,n=np.unique(tiles,axis=0,return_inverse=True,return_counts=True)
    inv=inv.ravel();rc=np.bincount(inv[keep],minlength=len(u));assert np.all(rc>0)
    assert np.array_equal(rc,np.bincount(inv[b],minlength=len(u)))
    assert len(sel)==108106 and len(np.unique(cells(sel,1.),axis=0))==28670
    r=dict(stage='Map-3-F4-normal-retention',case=CASE,rule='same balanced-26 quota per occupied 1m voxel; source K12-valid normals first, deterministic original-index hash ties',
        original_map_sha256=FULL,retained_map_sha256=digest(raw),retained_payload_sha256=digest(sel.tobytes()),full_points=len(a),retained_points=len(sel),
        retained_point_fraction=len(sel)/len(a),full_occupied_tiles=len(u),retained_occupied_tiles=len(u),tile_size_m=20.,
        retained_tile_fraction=1.,full_occupied_1m_voxels=28670,retained_occupied_1m_voxels=28670,
        inventory=[dict(ix=int(i),iy=int(j),points=int(k),retained_points=int(c),retained=True) for (i,j),k,c in zip(u,n,rc)],
        retained_pcd_bytes=len(raw),full_pcd_bytes=Path(path).stat().st_size,all_coordinates_unchanged=True,original_order_preserved=True,
        original_full_map_used_for_source_only_selection_and_bootstrap=True,normal_model_recomputed_only_on_retained_points=True,
        query_truth_read=False,query_data_used_for_retention=False,gnss_used_for_retention=False,no_temporal_mask=True,static_retention_not_dynamic_loading=True,promotion=False)
    return raw,r
def prepare(o):
    b,r=crop(o/'map.pcd');assert r==json.loads((H/'NORMAL_PLAN.json').read_text())
    (o/'retained-map.pcd').write_bytes(b);(o/'spatial-map.json').write_text(json.dumps(r,indent=2)+'\n')
def verify(o):
    r=json.loads((H/'NORMAL_PLAN.json').read_text());assert r==json.loads((o/'spatial-map.json').read_text())
    assert sha(o/'map.pcd')==r['original_map_sha256'] and sha(o/'retained-map.pcd')==r['retained_map_sha256']
    return r
if __name__=='__main__':
    _,r=crop(Path(sys.argv[1]));local=json.loads(Path(sys.argv[2]).read_text())['models'][CASE]
    assert r['retained_map_sha256']==local['map_sha256'] and r['retained_payload_sha256']==local['payload_sha256']
    (H/'NORMAL_PLAN.json').write_text(json.dumps(r,indent=2)+'\n')
    print(r['retained_map_sha256'])
