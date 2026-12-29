"""Deterministic nested spatial coverage stress, using ONLY the frozen map.
Map coordinate system unchanged; physically omit complete XY tiles.
"""
import hashlib,json
from pathlib import Path
import numpy as np
TILE_M=20.0
CASES={'tiles-100':4,'tiles-75':3,'tiles-50':2,'tiles-25':1}
def digest(data):return hashlib.sha256(data).hexdigest()
def sha(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read_pcd(path):
    with Path(path).open('rb') as f:
        h={}
        while True:
            b=f.readline();assert b and len(b)<1024
            v=b.decode('ascii').split()
            if v and not v[0].startswith('#'):h[v[0]]=v[1:]
            if v[:1]==['DATA']:break
        names=h['FIELDS'];n=len(names)
        assert names in (['x','y','z'],['x','y','z','intensity']) and h['DATA']==['binary']
        assert h['SIZE']==['4']*n and h['TYPE']==['F']*n and h.get('COUNT',['1']*n)==['1']*n
        raw=f.read();assert len(raw)==int(h['POINTS'][0])*n*4
    rows=np.frombuffer(raw,dtype='<f4').reshape(-1,n)
    assert len(rows)>=100 and np.isfinite(rows[:,:3]).all()
    return names,rows
def pcd_bytes(names,rows):
    n=len(names);m=len(rows);assert rows.shape==(m,n)
    header=['# .PCD v0.7 - Point Cloud Data file format','VERSION 0.7','FIELDS '+' '.join(names),'SIZE '+' '.join(['4']*n),'TYPE '+' '.join(['F']*n),'COUNT '+' '.join(['1']*n),
      f'WIDTH {m}','HEIGHT 1','VIEWPOINT 0 0 0 1 0 0 0',f'POINTS {m}','DATA binary']
    return ('\n'.join(header)+'\n').encode('ascii')+rows.astype('<f4',copy=False).tobytes(order='C')
def tile_rows(x):return np.floor(x[:,:2].astype(np.float64)/TILE_M).astype(np.int64)
def tile_class(x):return np.mod(x[:,0]+2*x[:,1],4)
def crop(path,case,expected_full_sha):
    assert case in CASES and sha(path)==expected_full_sha
    names,rows=read_pcd(path);tiles=tile_rows(rows)
    uniq,counts=np.unique(tiles,axis=0,return_counts=True)
    classes=tile_class(uniq);keep=tile_class(tiles)<CASES[case]
    selected=rows[keep];assert len(selected)>=100 and 0<len(selected)<=len(rows)
    assert (len(selected)==len(rows))==(case=='tiles-100')
    occupied=classes<CASES[case];assert 0<occupied.sum()<=len(uniq)
    assert (occupied.sum()==len(uniq))==(case=='tiles-100')
    assert len(selected)==counts[occupied].sum()
    output=pcd_bytes(names,selected)
    record=dict(stage='Map-3-C1-spatial-retention',case=case,tile_size_m=TILE_M,tile_origin_xy_m=[0.,0.],tile_class_rule='(floor(x/20)+2*floor(y/20)) mod 4 < retained_classes',
      retained_classes=CASES[case],nominal_class_fraction=CASES[case]/4,original_map_sha256=expected_full_sha,retained_map_sha256=digest(output),
      retained_payload_sha256=digest(selected.astype('<f4',copy=False).tobytes()),full_points=len(rows),retained_points=len(selected),
      retained_point_fraction=float(len(selected)/len(rows)),full_occupied_tiles=len(uniq),retained_occupied_tiles=int(occupied.sum()),
      retained_tile_fraction=float(occupied.mean()),retained_pcd_bytes=len(output),full_pcd_bytes=Path(path).stat().st_size,
      inventory=[dict(ix=int(i),iy=int(j),points=int(n),retained=bool(k)) for (i,j),n,k in zip(uniq,counts,occupied)],
      all_coordinates_unchanged=True,original_order_preserved=True,normal_model_recomputed_only_on_retained_points=True,
      original_full_map_used_for_bootstrap_only=True,query_truth_read=False,query_data_used_for_retention=False,gnss_used_for_retention=False,
      no_temporal_mask=True,static_retention_not_dynamic_loading=True,promotion=False)
    return output,record
def prepare(o,case,expected_full_sha):
    o=Path(o);b,r=crop(o/'map.pcd',case,expected_full_sha)
    (o/'retained-map.pcd').write_bytes(b)
    (o/'spatial-map.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
    return r
def verify(o,expected_full_sha,case):
    o=Path(o);b,r=crop(o/'map.pcd',case,expected_full_sha)
    assert json.loads((o/'spatial-map.json').read_text())==r
    assert sha(o/'retained-map.pcd')==r['retained_map_sha256']
    names,rows=read_pcd(o/'retained-map.pcd')
    assert len(rows)==r['retained_points'] and np.all(tile_class(tile_rows(rows))<CASES[case])
    return r
