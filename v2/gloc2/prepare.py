"""Create a single fixed geometry-only input and separate point witness artifact."""
import sys,hashlib
from pathlib import Path as P
import numpy as np
from scipy.spatial import cKDTree
from geometry import pcd,voxel,dump,sha
raw,inp,hold=map(P,sys.argv[1:4]); inp.mkdir(exist_ok=True);hold.mkdir(exist_ok=True)
m=pcd(raw/'map.pcd'); assert len(m)==416818
np.save(inp/'map.npy',m)
queries=sorted((raw/'query').glob('q*.pcd'));assert len(queries)==587
selected=sorted(queries,key=lambda p:hashlib.sha256(('gloc2-fixed-20261228:'+p.name).encode()).digest())[:8]
qmeta=[]
for f in selected:
    q=pcd(f);rng=np.random.default_rng(int.from_bytes(hashlib.sha256(f.name.encode()).digest()[:8],'little'))
    perm=rng.permutation(len(q));n=3*len(q)//4
    np.save(inp/(f.stem+'.npy'),q[perm[:n]]);np.save(hold/(f.stem+'.npy'),q[perm[n:]])
    qmeta.append({'id':f.stem,'n':len(q),'solver':n,'witness':len(q)-n,'source_sha256':sha(f)})
# Grid observation hypotheses derived entirely from map occupied cells, not query or trajectories.
q=np.floor(m/np.array([12.,12.,4.])).astype(int);cells,cnt=np.unique(q,axis=0,return_counts=True)
cells=cells[cnt>=60]
centers=(cells+.5)*[12.,12.,4.]
eligible=len(centers)
# Map-only farthest-point coverage from lexicographically first center.
if len(centers)>128:
    pick=[0];d=np.sum((centers-centers[0])**2,axis=1)
    for _ in range(127):
        j=int(np.argmax(d));pick.append(j);d=np.minimum(d,np.sum((centers-centers[j])**2,axis=1))
    centers=centers[pick]
tree=cKDTree(m[:,:2]);db=[];adir=inp/'anchors';adir.mkdir(exist_ok=True)
for c in centers:
    ids=tree.query_ball_point(c[:2],30.0);x=m[ids]-c
    # +/- 12 m height encompasses local floor structures; no query height is used.
    x=x[np.abs(x[:,2])<=12]
    x=voxel(x,.35,14000)
    if len(x)<150:continue
    idx=len(db);np.save(adir/(f'a{idx:03d}.npy'),x)
    db.append({'id':idx,'center':c.tolist(),'points':len(x)})
assert db
manifest={'scope':'construction_geometry_only','source_artifact_id':17985711753,'map_points':len(m),'map_sha256':sha(inp/'map.npy'),'queries':qmeta,'anchors':db,'eligible_grid_cells':eligible,'retained_centers_before_min_points':len(centers),'retained_anchors':len(db),'anchor_grid_xyz_m':[12,12,4],'radius_xy_m':30,'half_height_m':12,'voxel_m':.35,'pose_truth':False}
dump(inp/'manifest.json',manifest)
dump(hold/'manifest.json',{'scope':'same_scan_point_witness_only','queries':[{'id':q['id'],'n':q['witness'],'sha256':sha(hold/(q['id']+'.npy'))} for q in qmeta]})
print(json_summary:=str({'map_points':len(m),'queries':[(q['id'],q['solver'],q['witness']) for q in qmeta],'eligible':eligible,'anchors':len(db)}),flush=True)
