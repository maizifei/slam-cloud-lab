"""Map-only exact-record retention. No query, GNSS, trajectory, or score input."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map3c'))
from spatial_geometry import read_pcd,pcd_bytes,sha,digest,tile_rows
BUDGET={'balanced-52':216842,'balanced-26':108106,'historical-light':272031}
FULL='cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5'
def balanced(rows,budget):
    # All occupied map-only 1m voxels represented; allocate remaining records
    # evenly by within-cell normalized rank. Nested, stable, original row order.
    cells=np.floor(rows[:,:3].astype(np.float64)).astype(np.int64)
    u,inv,count=np.unique(cells,axis=0,return_inverse=True,return_counts=True)
    inv=inv.ravel();assert len(u)<=budget<=len(rows)
    # Multiplicative integer permutation of original record index; no RNG.
    idx=np.arange(len(rows),dtype=np.int64);key=(idx*2654435761)%4294967296
    order=np.lexsort((idx,key,inv))
    ranks=np.arange(len(rows))-np.repeat(np.cumsum(count)-count,count)
    priority=ranks/count[inv[order]]
    pick=order[np.lexsort((order,priority))[:budget]]
    keep=np.zeros(len(rows),bool);keep[pick]=True
    assert len(np.unique(inv[keep]))==len(u)
    return keep
def historical(rows):
    m=json.loads((H/'HISTORICAL_LIGHT.json').read_text())
    assert m['map_sha256']==FULL and m['source_sequence']=='construction_seq1' and not m['query_data_used_for_retention'] and m['verified_exact_record_multiset_per_tile']
    tile=np.floor(rows[:,:2].astype(np.float64)/10).astype(np.int64)
    keep=np.zeros(len(rows),bool)
    for k,x in sorted(m['files'].items()):
        k2=(tile==x['xy']).all(axis=1)
        assert k2.sum()==x['count']
        # Compare the original full-map tile multiset to the independently
        # frozen historical tile payload digest (order-insensitive).
        raw=rows[k2];assert digest(np.sort(raw.view('V'+str(raw.shape[1]*4)).ravel()).tobytes())==x['sorted_record_sha256']
        keep|=k2
    return keep
def verify_historical_archive(root):
    sys.path.insert(0,str(H.parent/'map0'))
    from audit_construction import extracted_receipt,LOCK
    root=Path(root);extracted_receipt(root,LOCK['artifacts']['light'])
    m=json.loads((H/'HISTORICAL_LIGHT.json').read_text())
    unlocked=json.loads((root/'manifest.json').read_text())
    assert m['verified_exact_record_multiset_per_tile']
    for key,x in unlocked['files'].items():
        saved=m['files'][key];assert all(saved[k]==v for k,v in x.items())
        f=root/x['file'];assert sha(f)==x['sha256']
        raw=f.read_bytes().split(b'DATA binary\n',1)[1];width=len(raw)//x['count']
        assert len(raw)==width*x['count'] and digest(np.sort(np.frombuffer(raw,dtype='V'+str(width))).tobytes())==saved['sorted_record_sha256']
    assert set(unlocked['files'])==set(m['files'])
    print('historical retained map archive tree and original record locks verified',flush=True)
def crop(path,case):
    assert case in BUDGET and sha(path)==FULL
    names,rows=read_pcd(path)
    keep=historical(rows) if case=='historical-light' else balanced(rows,BUDGET[case])
    sel=rows[keep];assert len(sel)==BUDGET[case]
    tiles=tile_rows(rows);u,inv,count=np.unique(tiles,axis=0,return_inverse=True,return_counts=True)
    inv=inv.ravel();rc=np.bincount(inv[keep],minlength=len(u))
    vox=lambda a:len(np.unique(np.floor(a[:,:3].astype(np.float64)).astype(np.int64),axis=0))
    b=pcd_bytes(names,sel)
    if case.startswith('balanced'):assert np.all(rc>0) and vox(sel)==vox(rows)
    r=dict(stage='Map-3-E1-coverage-retention',case=case,rule='historical fixed 10m tiles' if case=='historical-light' else 'nested density retention: 1m XYZ voxels, normalized in-cell rank, deterministic original-index ordering',
        original_map_sha256=FULL,retained_map_sha256=digest(b),retained_payload_sha256=digest(sel.tobytes()),
        full_points=len(rows),retained_points=len(sel),retained_point_fraction=len(sel)/len(rows),
        full_occupied_tiles=len(u),retained_occupied_tiles=int((rc>0).sum()),tile_size_m=20.0,
        retained_tile_fraction=float((rc>0).mean()),full_occupied_1m_voxels=vox(rows),retained_occupied_1m_voxels=vox(sel),
        inventory=[dict(ix=int(i),iy=int(j),points=int(n),retained_points=int(c),retained=bool(c)) for (i,j),n,c in zip(u,count,rc)],
        retained_pcd_bytes=len(b),full_pcd_bytes=Path(path).stat().st_size,all_coordinates_unchanged=True,original_order_preserved=True,
        normal_model_recomputed_only_on_retained_points=True,original_full_map_used_for_bootstrap_only=True,
        query_truth_read=False,query_data_used_for_retention=False,
        gnss_used_for_retention=False if case.startswith('balanced') else None,
        no_temporal_mask=True,static_retention_not_dynamic_loading=True,promotion=False)
    return b,r
def prepare(o,case):
    b,r=crop(o/'map.pcd',case)
    assert r==json.loads((H/'COVERAGE_PLAN.json').read_text())[case]
    (o/'retained-map.pcd').write_bytes(b);(o/'spatial-map.json').write_text(json.dumps(r,indent=2)+'\n')
    return r
def verify(o,case):
    _,r=crop(o/'map.pcd',case)
    assert r==json.loads((H/'COVERAGE_PLAN.json').read_text())[case]==json.loads((o/'spatial-map.json').read_text())
    assert sha(o/'retained-map.pcd')==r['retained_map_sha256']
    return r
if __name__=='__main__':
    if sys.argv[1]=='verify-historical-archive':
        verify_historical_archive(Path(sys.argv[2]));sys.exit(0)
    path=Path(sys.argv[1]);names,rows=read_pcd(path);a,b=balanced(rows,BUDGET['balanced-52']),balanced(rows,BUDGET['balanced-26'])
    assert not np.any(b&~a)
    plan={k:crop(path,k)[1] for k in BUDGET}
    (H/'COVERAGE_PLAN.json').write_text(json.dumps(plan,indent=2)+'\n')
    print({k:(v['retained_points'],v['retained_occupied_tiles'],v['retained_occupied_1m_voxels']) for k,v in plan.items()})
