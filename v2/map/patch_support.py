"""Add a second, dense scan-end packet only; existing mapping/matching unchanged."""
import argparse,hashlib
from pathlib import Path
from patch_split import LOCKS,once,wrapper,mapping
def dense_wrapper(s):
    s=wrapper(s)
    anchor=('"/lio/body/cloud_pose", 10);\n'
            '  super_lio::msg::CloudPose cloud_pose;\n'
            '  pcl::toROSMsg(*pc, cloud_pose.cloud);\n'
            '  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);')
    return once(s,anchor,anchor.replace('/lio/body/cloud_pose", 10','/lio/map_observation_dense", 20')+'\n  cloud_pose.cloud.header.frame_id = "imu";')
def dense_mapping(s):
    s=mapping(s)
    anchor='    data_wrapper_->pub_cloud_world_pose(ds_undistort_, state);'
    return once(s,anchor,anchor+'\n    data_wrapper_->pub_cloud_body_pose(scan_undistort_full_, state);')
def main():
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    changes=[]
    for name,fn in zip(LOCKS,(dense_wrapper,dense_mapping)):
        path=a.root/name;b=path.read_bytes()
        if hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()!=LOCKS[name]:raise ValueError('source lock mismatch '+name)
        changes.append((path,fn(b.decode())))
    for path,data in changes:path.write_text(data)
if __name__=='__main__':main()
