"""Source-only geometry preflight; no query scans or truth, no graph or promotion."""
import json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3e'))
from coverage_geometry import FULL,BUDGET,balanced,read_pcd,pcd_bytes,sha,digest,tile_rows
sys.path.insert(0,str(U/'map2e'))
from guard import GuardModels
sys.path.insert(0,str(U/'map0'))
from audit_construction import extracted_receipt,LOCK
def cells(x,s):return np.floor(x[:,:3].astype(np.float64)/s).astype(np.int64)
def select(a,b,ok):
    xyz=a[:,:3].astype(np.float64)
    c,inv,n=np.unique(cells(a,1.),axis=0,return_inverse=True,return_counts=True)
    inv=inv.ravel();quota=np.bincount(inv[b],minlength=len(c));assert np.all(quota>=1)
    ids=np.arange(len(a));perm=np.lexsort((ids,inv));starts=np.r_[0,np.cumsum(n)]
    patch=np.zeros(len(a),bool);hybrid=patch.copy();valid=patch.copy()
    priority=(ids*2654435761)%4294967296
    for i,q in enumerate(quota):
        j=perm[starts[i]:starts[i+1]]
        # Original K12 geometry only: choose a qualified point near cell centre,
        # retain its nearby ORIGINAL points; don't synthesize/average geometry.
        dist=np.sum((xyz[j]-(c[i]+.5))**2,axis=1)
        anchor=j[np.lexsort((j,dist,~ok[j]))[0]]
        near=np.sum((xyz[j]-xyz[anchor])**2,axis=1)
        order=j[np.lexsort((j,near))]
        patch[order[:q]]=True
        half=(q+1)//2;hybrid[order[:half]]=True
        left=j[b[j]&~hybrid[j]]
        assert len(left)>=q-half
        hybrid[left[np.argsort(priority[left],kind='stable')[:q-half]]]=True
        # Alternative preserves the baseline spatial quotas but prioritizes
        # source K12-valid points over unqualified ones; deterministic tie hash.
        order=j[np.lexsort((j,priority[j],~ok[j]))]
        valid[order[:q]]=True
    for mask in (patch,hybrid,valid):
        assert np.array_equal(np.bincount(inv[mask],minlength=len(c)),quota)
    return {'balanced-26':b,'patch-26':patch,'hybrid-26':hybrid,'normal-priority-26':valid}
def evaluate(path,mask,a,names,out,case):
    raw=a[mask];f=out/f'{case}.pcd';f.write_bytes(pcd_bytes(names,raw))
    m=GuardModels(f);stats=m.stats()['selected_map_model'];assert len(raw)==stats['points']==108106
    d,i=m.base.k.query(a[:,:3],k=1,workers=2)
    # Representation of source points only, not a query registration score.
    near=d<.5;v=m.model.ok[i];k=m.base.ok[i]
    cell_count=lambda x,s:len(np.unique(cells(x,s),axis=0))
    outp=dict(case=case,points=len(raw),map_sha256=sha(f),payload_sha256=digest(raw.tobytes()),model=stats,
        retained_20m_tiles=len(np.unique(tile_rows(raw),axis=0)),retained_1m_voxels=cell_count(raw,1.),retained_025m_voxels=cell_count(raw,.25),
        k12_occupied_1m_voxels=cell_count(raw[m.base.ok],1.),union_valid_occupied_1m_voxels=cell_count(raw[m.model.ok],1.),
        source_nearest_distance_p95_m=float(np.quantile(d,.95)),source_nearest_distance_p99_m=float(np.quantile(d,.99)),
        source_fraction_within_05m=float(near.mean()),source_nearest_k12_valid_within_05m_fraction=float((near&k).mean()),
        source_nearest_union_valid_within_05m_fraction=float((near&v).mean()),
        source_only_not_query_accuracy=True)
    assert outp['retained_20m_tiles']==53 and outp['retained_1m_voxels']==28670
    f.unlink()  # exact deterministic digest; no large redundant PCD artifact
    return outp
def run(root,out):
    root=Path(root);out=Path(out);out.mkdir(parents=True,exist_ok=True)
    extracted_receipt(root,LOCK['artifacts']['full']);path=root/'map.pcd';assert sha(path)==FULL
    names,a=read_pcd(path);assert len(a)==416818
    full=GuardModels(path);b=balanced(a,BUDGET['balanced-26'])
    masks=select(a,b,full.base.ok)
    res={case:evaluate(path,k,a,names,out,case) for case,k in masks.items()}
    old=json.loads((U/'map3e/COVERAGE_PLAN.json').read_text())['balanced-26']
    assert res['balanced-26']['map_sha256']==old['retained_map_sha256']
    assert res['balanced-26']['model']==dict(k12_valid=5175,k6_valid=49908,k6_only=46089,valid=51264,points=108106)
    z=dict(stage='Map-3-F4-source-only-patch-preflight',full_map_sha256=FULL,full_model=full.stats()['selected_map_model'],
        full_025m_voxels=len(np.unique(cells(a,.25),axis=0)),same_per_1m_voxel_quota=True,models=res,source_map_only=True,
        no_query_data=True,gnss_used=False,no_factor_emission=True,formal_accuracy_admission=False,promotion=False)
    (out/'report.json').write_text(json.dumps(z,indent=2,allow_nan=False)+'\n');print(json.dumps(z,indent=2))
if __name__=='__main__':run(*sys.argv[1:])
