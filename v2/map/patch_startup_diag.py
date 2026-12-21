"""Opt-in diagnostics only, pinned upstream source with original gravity patch.
The two devices use their original QoS depths. No numerical algorithm changes.
"""
import argparse,hashlib
from pathlib import Path
LOCKS={
 'src/super_lio/src/ros/ROSWrapper.cpp':'d246f35164f3def62dcc62bffa3b8e2bdb76606b',
 'src/super_lio/src/lio/super_lio.cpp':'9e0d95db0c45b5f9c176e7c72a74282db3644b61',
 'src/super_lio/src/lio/super_lio_reloc.cpp':'405cdbf2d3d18276ba64a5ae18f1d8a09d2cb6ba',
}
def once(s,a,b):
    if s.count(a)!=1:raise ValueError('source shape mismatch: '+a)
    return s.replace(a,b,1)
def ros(s):
    s=once(s,'#include <algorithm>','#include <algorithm>\n#include <fstream>\n#include <cstdlib>')
    s=once(s,'namespace {\n','''namespace {

template<class Stamp>
void map_diag_stamp(bool lidar, const Stamp& h) {
  const char* dir = std::getenv("MAP_DIAG_RECEIPT_DIR");
  if (!dir) return;
  static std::ofstream im(std::string(dir)+"/imu.stamps", std::ios::out|std::ios::trunc);
  static std::ofstream li(std::string(dir)+"/lidar.stamps", std::ios::out|std::ios::trunc);
  auto& out = lidar ? li : im;
  out << h.sec << ' ' << h.nanosec << '\\n';
  out.flush();
  if (!out) throw std::runtime_error("map diagnostic callback receipt error");
}
''')
    s=once(s,'  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(','''  const char* reliable = std::getenv("MAP_DIAG_RELIABLE");
  if (reliable && std::string(reliable)=="1") {
    imu_qos.reliable();
    lidar_qos.reliable();
  }

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(''')
    s=once(s,'void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){','''void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){
  map_diag_stamp(false,msg->header.stamp);''')
    return once(s,'void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg){','''void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg){
  map_diag_stamp(true,msg->header.stamp);''')
def reloc(s):
    s=once(s,'  init_frame_count++;','''  init_frame_count++;
  LOG(INFO) << std::setprecision(17) << "MAP_DIAG_INIT_FRAME start=" << measures_.lidar.start_time
            << " end=" << measures_.lidar.end_time << " frame=" << init_frame_count
            << " lidar_points=" << measures_.lidar.pc->size() << " imu_count=" << measures_.imu.size();''')
    s=once(s,'#include <cmath>','#include <cmath>\n#include <iomanip>')
    s=once(s,'  icp.align(*unused_result, ndt.getFinalTransformation());','''  icp.align(*unused_result, ndt.getFinalTransformation());
  LOG(INFO) << std::setprecision(17) << "MAP_DIAG_ICP stamp=" << measures_.lidar.end_time
            << " frames=" << init_frame_count << " points=" << init_obs_data_->size()
            << " imu=" << imu_cout << " mean_acc=" << mean_acce.transpose()
            << " mean_gyro=" << mean_gyro.transpose()
            << " ndt_ok=" << ndt.hasConverged() << " icp_ok=" << icp.hasConverged()
            << " score=" << icp.getFitnessScore()
            << " init_guess=" << init_guess_T << " candidate=" << icp.getFinalTransformation();''')
    return s
def observe(s):
    s=once(s,'#include <cmath>','#include <cmath>\n#include <iomanip>')
    s=once(s,'    HTVr = sum_HTVr.cast<scalar>();','''    HTVr = sum_HTVr.cast<scalar>();
    // Read-only telemetry after all parallel accumulator work has joined.
    std::size_t used = 0;
    for(std::size_t j=0;j<effect_knn_num_;++j)
      if(effect_mask_[effect_knn_idxs_[j]]) ++used;
    LOG(INFO) << std::setprecision(17) << "MAP_DIAG_OBS stamp=" << measures_.lidar.end_time
              << " iter=" << iter_num << " pts=" << ptsize
              << " candidates=" << effect_knn_num_ << " used=" << used
              << " info_trace=" << sum_HTVH.trace() << " rhs_norm=" << sum_HTVr.norm()
              << " norm=" << pose.t_.norm();''')
    return s
def main():
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    for name,fn in zip(LOCKS,(ros,observe,reloc)):
        p=a.root/name;b=p.read_bytes()
        git_sha=hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()
        if git_sha!=LOCKS[name]:raise ValueError('upstream git blob changed: '+name)
        p.write_text(fn(b.decode()))
if __name__=='__main__':main()
