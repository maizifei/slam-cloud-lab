"""Exact tile-order one-to-one geometry witness for this pinned GLIM compiler."""
import json, sys
from pathlib import Path
import numpy as np
from e06_b2d_geometry import locked, pcd, sha, snapshot, write

def verify(ds,source,native,export,before,out,admitted_points=None):
    a=locked(ds,source) if admitted_points is None else admitted_points
    if admitted_points is not None: assert np.array_equal(pcd(source),a)
    lock=json.loads(before.read_text())
    assert snapshot(native)==lock, "native bytes differ from frozen original"
    index=json.loads((native/'map_index.json').read_text())
    assert index['format']=='glim_localization_map' and index['source']=='pcd'
    tiles=index['submaps'];assert len(tiles)==index['num_submaps']
    keys=np.floor(a[:,:2].astype(np.float64)/100).astype(np.int64)
    expect={tuple(t) for t in np.unique(keys,axis=0)}
    seen=set();records=[];cursor=0
    b=pcd(export) if export is not None else None
    if b is not None: assert b.shape==a.shape
    for i,tile in enumerate(tiles):
        assert tile['id']==i and tile['path']==f'{i:06d}'
        T=np.asarray(tile['T_world_origin'],dtype=float).reshape(4,4)
        assert np.isfinite(T).all() and np.array_equal(T[:3,:3],np.eye(3)) and np.array_equal(T[3],[0,0,0,1])
        key=tuple(np.floor(T[:2,3]/100).astype(int));assert key in expect and key not in seen
        seen.add(key)
        mask=np.all(keys==key,axis=1)
        original=a[mask].astype(np.float64) # boolean indexing preserves source row order
        path=native/tile['path']/'points_compact.bin'
        n=tile['num_points'];assert len(original)==n and path.stat().st_size==12*n
        raw=np.fromfile(path,dtype='<f4').reshape(n,3)
        assert np.isfinite(raw).all()
        world=raw.astype(np.float64)+T[:3,3]
        delta=float(np.max(np.abs(world-original)))
        exp_error=None;decoded_error=None
        if b is not None:
            exported=b[cursor:cursor+n].astype(np.float64)
            assert len(exported)==n
            exp_error=float(np.max(np.abs(exported-original)))
            decoded_error=float(np.max(np.abs(exported-world)))
        records.append(dict(id=i,grid_xy=list(map(int,key)),points=n,
                            max_native_source_component_m=delta,
                            max_export_source_component_m=exp_error,
                            max_export_decoded_component_m=decoded_error))
        cursor+=n
    assert seen==expect and cursor==len(a)
    maximum=max(t['max_native_source_component_m'] for t in records)
    exp_max=max(t['max_export_source_component_m'] for t in records) if b is not None else None
    decoded_max=max(t['max_export_decoded_component_m'] for t in records) if b is not None else None
    immutable=snapshot(native)==lock
    gate=immutable and maximum<=1e-4 and b is not None and exp_max<=1e-4 and decoded_max<=1e-4
    result=dict(dataset=ds,source_sha256=sha(source),points=len(a),tiles=len(tiles),
                tile_order=records,source_bijective_partition=True,native_immutable=immutable,
                max_native_source_component_m=maximum,max_export_source_component_m=exp_max,
                max_export_decoded_component_m=decoded_max,export_sha256=sha(export) if export else None,
                geometry_pass=bool(gate),threshold_m=1e-4,
                comparator='floor XY/100; original row order per tile; GLIM submap order; no alignment, NN, or sorting of float coordinates',
                native_files=lock,localization_tested=False)
    write(out,result)
    if b is not None: assert gate, "native reload or one-to-one geometry mismatch"
    return result

if __name__=='__main__':
    ds,src,nat,exp,before,out=sys.argv[1:]
    verify(ds,Path(src),Path(nat),None if exp=='-' else Path(exp),Path(before),Path(out))
