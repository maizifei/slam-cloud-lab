"""Build independent source-only geometry from atomic scan/pose evidence."""
import json,hashlib,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from contracts import read,write
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def verify_tape(p,seq):
    m=read(p/'source-manifest.json');assert m['sequence']==seq and m['source_qualification_pass'] and not m['gnss_replayed'] and not m['query_reference_runtime'] and not m['prior_map_available_to_frontend']
    assert set(m['files'])=={f.relative_to(p).as_posix() for f in p.rglob('*') if f.is_file() and f.name!='source-manifest.json'}
    for k,v in m['files'].items():assert sha(p/k)==v,k
    return m
def pcd(p):
    with p.open('rb') as f:
        h={}
        for _ in range(32):
            a=f.readline().decode('ascii').split()
            if a and not a[0].startswith('#'):h[a[0]]=a[1:]
            if a[:1]==['DATA']:break
        assert h['DATA']==['binary'] and h['FIELDS'] in (['x','y','z'],['x','y','z','intensity'])
        n=len(h['FIELDS']);assert h['SIZE']==['4']*n and h['TYPE']==['F']*n and h['COUNT']==['1']*n
        b=np.frombuffer(f.read(),dtype='<f4').reshape(-1,n)[:,:3]
        assert len(b)==int(h['POINTS'][0]) and np.isfinite(b).all()
        return b
def scan_rows(p):
    a=[]
    for line in (p/'dense/packets.txt').read_text().splitlines():
        n,t,*q=line.split();assert Path(n).name==n
        a.append((p/'dense'/n,int(t),np.array(list(map(float,q)))))
    assert all(a[i][1]<a[i+1][1] for i in range(len(a)-1))
    return a
def voxel(x,w,d):
    k=np.floor(x/d).astype(np.int64)
    keys,idx=np.unique(k,axis=0,return_inverse=True)
    c=np.bincount(idx,weights=w)
    v=np.column_stack([np.bincount(idx,weights=x[:,i]*w)/c for i in range(3)])
    return v,c
def write_pcd(p,x):
    a=np.column_stack((x,np.zeros(len(x)))).astype('<f4')
    header=f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(a)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(a)}\nDATA binary\n'
    with p.open('wb') as f:f.write(header.encode());f.write(a.tobytes())
def build(tape,out):
    m=verify_tape(tape,'stadtgarten_seq1');assert m['role']=='source_only_map'
    out.mkdir(parents=True,exist_ok=True)
    # 0.25 m static voxel grid; use only source LiDAR in native IMU frame and
    # mapping-mode LIO. Deterministic per-voxel aggregate over all source epochs.
    d=.25;raw=0;xs=[];ws=[];arr=scan_rows(tape)
    for k,(p,t,q) in enumerate(arr):
        x=Rotation.from_quat(q[3:]).apply(pcd(p))+q[:3]
        raw+=len(x);v,w=voxel(x,np.ones(len(x)),d)
        xs.append(v);ws.append(w)
    x,w=voxel(np.concatenate(xs),np.concatenate(ws),d)
    assert int(w.sum())==raw and len(x)>10000 and len(arr)==m['dense_count']
    write_pcd(out/'map.pcd',x);assert len(pcd(out/'map.pcd'))==len(x)
    write(out/'report.json',dict(stage='Map-4S-Stadtgarten-source-map',source_sequence=m['sequence'],query_sequence_reserved='stadtgarten_seq2',source_manifest_sha256=sha(tape/'source-manifest.json'),source_local_sha256=m['files']['local.txt'],map_id='rtk_slam_stadtgarten_seq1_dense_voxel_v1',map_sha256=sha(out/'map.pcd'),point_count=len(x),raw_points=raw,scan_count=len(arr),voxel_m=d,span_m=np.ptp(x,axis=0).tolist(),frame='source_LIO_world',uses_query_data=False,uses_gnss_in_mapping=False,uses_survey_in_mapping=False,no_loop_closure=True,geometry_candidate_only=True,promotion=False))
if __name__=='__main__':build(*map(Path,sys.argv[1:]))
