"""Read-only packet adapter on exact pinned mapping frontend; no localization/filter feedback."""
import argparse,hashlib
from pathlib import Path
from patch_startup_diag import LOCKS,once,ros
def wrapper(s):
    s=ros(s)
    s=once(s,'"/lio/world/cloud_pose", 10);','"/lio/map_observation_input", 20);')
    s=once(s,'  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);','  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);\n  cloud_pose.cloud.header.frame_id = "imu";')
    return s
def mapping(s):
    s=once(s,'#include <cmath>','#include <cmath>\n#include <cstdlib>\n#include <iomanip>')
    return once(s,'  data_wrapper_->pub_odom(state);  ','''  data_wrapper_->pub_odom(state);
  static std::size_t split_count=0;
  if (std::getenv("MAP_SPLIT_PACKET") && (split_count++ % 10 == 0)) {
    // ds_undistort_ lives in the scan-end IMU frame; state timestamp is preserved.
    data_wrapper_->pub_cloud_world_pose(ds_undistort_, state);
    LOG(INFO) << std::setprecision(17) << "MAP_SPLIT_PACKET state_stamp=" << state.timestamp
              << " scan_end=" << measures_.lidar.end_time << " points=" << ds_undistort_->size();
  }
''')
def main():
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    for name,fn in [(next(iter(LOCKS)),wrapper),(list(LOCKS)[1],mapping)]:
        path=a.root/name;b=path.read_bytes()
        if hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()!=LOCKS[name]:raise ValueError('source lock mismatch '+name)
        path.write_text(fn(b.decode()))
if __name__=='__main__':main()
