#!/usr/bin/env python3
"""Validate native binary PCD and complete scan-rate mapping trajectory before publishing."""
import pathlib, sys, json, hashlib, os, shutil
import numpy as np
p,out,product=map(pathlib.Path,sys.argv[1:])
def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()
conv=json.loads(pathlib.Path("evidence/run13e1/construction_seq1/conversion.json").read_text())
expected=conv["written"]["/livox/lidar"]
traj=np.loadtxt(out/"mapping_imu.tum",ndmin=2)
assert traj.shape[1]==8 and np.isfinite(traj).all()
assert len(traj)>=.97*expected,(len(traj),expected)
assert np.all(np.diff(traj[:,0])>0)
assert np.max(np.diff(traj[:,0]))<2.0,"Trajectory gap exceeds 2 s"
assert abs(traj[-1,0]-conv["terminal_empty_audit"]["last_valid_lidar_s"])<1.0,"Missing end of mapping sequence"
assert np.max(abs(np.linalg.norm(traj[:,4:8],axis=1)-1))<.01
# PCL savePCDFileBinary format; parse header and preserve byte stride.
header={}
with p.open("rb") as f:
    for i in range(64):
        line=f.readline().decode("ascii").strip()
        if not line or line.startswith("#"):continue
        k,*v=line.split();header[k]=v
        if k=="DATA":break
    offset=f.tell()
assert header["DATA"]==["binary"],header
fields=header["FIELDS"]; sizes=list(map(int,header["SIZE"])); counts=list(map(int,header.get("COUNT",["1"]*len(fields))))
types=header["TYPE"]; n=int(header["POINTS"][0]); stride=sum(a*b for a,b in zip(sizes,counts))
assert n>=1000 and n==int(header["WIDTH"][0])*int(header["HEIGHT"][0])
assert p.stat().st_size-offset==stride*n
data=np.memmap(p,dtype=np.uint8,mode="r",offset=offset,shape=(n,stride))
axes=[]
for k in ("x","y","z"):
    i=fields.index(k); assert types[i]=="F" and sizes[i] in (4,8) and counts[i]==1
    o=sum(a*b for a,b in zip(sizes[:i],counts[:i]))
    axes.append(np.ndarray((n,),dtype="<f"+str(sizes[i]),buffer=data,offset=o,strides=(stride,)))
xyz=np.column_stack(axes)
assert np.isfinite(xyz).all()
lo=xyz.min(axis=0);hi=xyz.max(axis=0)
assert np.all(hi>lo) and np.linalg.norm(hi-lo)>10
assert np.all(traj[:,1:4]>=lo-5) and np.all(traj[:,1:4]<=hi+5),"Trajectory inconsistent with map bounds"
stats={"map_id":"rtk_slam_construction_seq1_lio_v1","source_sequence":"construction_seq1","query_sequence_reserved":"construction_seq2",
       "source_revision":os.environ["DATASET_REVISION"],"source_sha256":os.environ["DATASET_SHA256"],"lab_commit":os.environ.get("GITHUB_SHA"),
       "super_lio_commit":"c13c5de2b7c714f1a7242fb9867d41a9ead53c74","gravity_mode":"baseline","map_frame":"prior_map","upstream_frame":"world",
       "pose_child_frame":"imu","pose_format":"TUM t x y z qx qy qz qw, scan-rate IMU pose (sensor timestamp)",
       "georeference":{"status":"local_unaligned","transform_enu_map":None},"map_builder":"native Super-LIO mapping saveMap",
       "map_voxel_m":.25,"scan_downsample_m":.5,"point_count":n,"map_bytes":p.stat().st_size,"map_sha256":sha(p),
       "xyz_min_m":lo.tolist(),"xyz_max_m":hi.tolist(),"trajectory_count":len(traj),"converted_lidar_count":expected,
       "trajectory_fraction":len(traj)/expected,"trajectory_first_s":float(traj[0,0]),"trajectory_last_s":float(traj[-1,0]),"max_gap_s":float(np.max(np.diff(traj[:,0]))),
       "trajectory_length_m":float(np.linalg.norm(np.diff(traj[:,1:4],axis=0),axis=1).sum()),"trajectory_sha256":sha(out/"mapping_imu.tum"),
       "config_sha256":sha(out/"mapping.yaml"),"native_relocation_load_pass":False,"uses_gnss_in_mapping":False,"uses_query_data":False}
product.mkdir(exist_ok=True);shutil.copy2(p,product/"map.pcd")
for name in ("mapping_imu.tum","mapping.yaml"):shutil.copy2(out/name,product/name)
for name in ("source-revisions.txt","super-lio-gravity-experiment.patch"):shutil.copy2(pathlib.Path("evidence")/name,product/name)
shutil.copy2(pathlib.Path("evidence/run13e1/construction_seq1/conversion.json"),product/"conversion.json")
(product/"map_manifest.json").write_text(json.dumps(stats,indent=2)+"\n")
(out/"map_statistics.json").write_text(json.dumps(stats,indent=2)+"\n")
print(json.dumps(stats,indent=2))
