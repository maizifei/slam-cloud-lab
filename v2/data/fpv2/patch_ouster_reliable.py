"""Experiment-scoped reliable sensor QoS and exact callback stamp receipts.
Preserve C3-B-B point time patch and upstream default BEST_EFFORT.
"""
import argparse,hashlib
from pathlib import Path
from patch_ouster import SHA,patch,once
C3BB_PATCHED_SHA='923f50b6a3d7c759948ef27570711a9ffeb2123a5b68a66cfaeb0825c3536d37'
def reliable(s):
    s=once(s,'#include <algorithm>','#include <algorithm>\n#include <fstream>\n#include <cstdlib>')
    s=once(s,'namespace {\n','''namespace {

// The receipt is independent of the floating-point estimator timestamps.
// The two callbacks share a mutually-exclusive ROS callback group.
template<class Stamp>
void fpv2_trace_stamp(bool is_lidar, const Stamp& h) {
  const char* dir = std::getenv("FPV2_DELIVERY_DIR");
  if (!dir) return;
  static std::ofstream imu(std::string(dir) + "/imu.stamps", std::ios::out | std::ios::trunc);
  static std::ofstream lidar(std::string(dir) + "/lidar.stamps", std::ios::out | std::ios::trunc);
  auto& out = is_lidar ? lidar : imu;
  out << h.sec << ' ' << h.nanosec << '\\n';
  out.flush();
  if (!out) throw std::runtime_error("FPV2 callback receipt write failed");
}
''')
    s=once(s,'  const auto ouster_policy = this->declare_parameter<std::string>(','''  this->declare_parameter<bool>("lio.sensor.replay_reliable", false);
  const auto ouster_policy = this->declare_parameter<std::string>(''')
    s=once(s,'  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(','''  if (this->get_parameter("lio.sensor.replay_reliable").as_bool()) {
    imu_qos.reliable();
    lidar_qos.reliable();
  }

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(''')
    s=once(s,'void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){','''void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){
  fpv2_trace_stamp(false, msg->header.stamp);''')
    s=once(s,'void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){','''void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  fpv2_trace_stamp(true, msg->header.stamp);''')
    return s
def main():
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);a=p.parse_args()
    b=a.source.read_bytes()
    if hashlib.sha256(b).hexdigest()!=SHA:raise ValueError('upstream source digest changed')
    orig=patch(b.decode())
    if hashlib.sha256(orig.encode()).hexdigest()!=C3BB_PATCHED_SHA:raise ValueError('C3-B-B timing patch changed')
    a.source.write_text(reliable(orig))
if __name__=='__main__':main()
