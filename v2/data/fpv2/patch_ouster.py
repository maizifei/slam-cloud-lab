"""Experiment-only Ouster timing policy; strict upstream source lock."""
import argparse,hashlib
from pathlib import Path
SHA='afb0607a62823f9ba1cf44b2c34e22674d7ba39a3ee8823d288b4cdc23328da5'
POLICIES=('legacy_last_start','max_start','max_end')
def once(s,a,b):
    if s.count(a)!=1:raise ValueError('unexpected source: '+a)
    return s.replace(a,b,1)
def patch(s):
    s=once(s,'  LoadParamFromRos(*this);','''  LoadParamFromRos(*this);
  const auto ouster_policy = this->declare_parameter<std::string>(
      "lio.sensor.ouster_time_policy", "legacy_last_start");
  if (ouster_policy != "legacy_last_start" && ouster_policy != "max_start" &&
      ouster_policy != "max_end") throw std::invalid_argument("invalid Ouster time policy");''')
    before,rest=s.split('case OUSTER:',1)
    case,after=rest.split('  default:',1)
    case=once(case,'    lidar_data.start_time = stampToSec(msg->header.stamp);','''    const double header_time = stampToSec(msg->header.stamp);
    lidar_data.start_time = header_time;
    double max_offset_time = 0.0;''')
    case=once(case,'      offset_time = pt.t * 1e-9;','''      offset_time = pt.t * 1e-9;
      max_offset_time = std::max(max_offset_time, static_cast<double>(offset_time));''')
    case=once(case,'    lidar_data.end_time = lidar_data.start_time + offset_time;','''    if (lidar_data.pc->empty()) break;
    const auto policy = this->get_parameter("lio.sensor.ouster_time_policy").as_string();
    const double duration = policy == "legacy_last_start" ? offset_time : max_offset_time;
    if (policy == "max_end") {
      lidar_data.start_time = header_time - duration;
      lidar_data.end_time = header_time;
    } else {
      lidar_data.end_time = lidar_data.start_time + duration;
    }
    RCLCPP_INFO(this->get_logger(),
        "FPV2_SCAN policy=%s header=%.9f start=%.9f end=%.9f last=%.9f max=%.9f points=%zu",
        policy.c_str(), header_time, lidar_data.start_time, lidar_data.end_time,
        static_cast<double>(offset_time), max_offset_time, lidar_data.pc->size());''')
    return before+'case OUSTER:'+case+'  default:'+after
def main():
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);a=p.parse_args()
    b=a.source.read_bytes()
    if hashlib.sha256(b).hexdigest()!=SHA:raise ValueError('upstream source digest changed')
    a.source.write_text(patch(b.decode()))
if __name__=='__main__':main()
