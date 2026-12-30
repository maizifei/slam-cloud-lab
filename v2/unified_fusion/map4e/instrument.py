"""Exact source-lock, diagnostic-only instrumentation for native Super-LIO.
Only kf_init and Output observability; no updates to estimator or matcher.
"""
import hashlib,sys,json
from pathlib import Path
SOURCE='src/super_lio/src/lio/super_lio.cpp'
BLOB='9e0d95db0c45b5f9c176e7c72a74282db3644b61'
def blob(x):return hashlib.sha1(b'blob '+str(len(x)).encode()+b'\0'+x).hexdigest()
def one(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)
INIT=r'''
  if (const char* dir = std::getenv("MAP4_NATIVE_TRACE_DIR")) {
    std::ofstream f(std::filesystem::path(dir) / "native-init.csv");
    f << std::setprecision(17) << imu_cout << ',' << acce_norm << ',' << scale
      << ',' << mean_acce.x() << ',' << mean_acce.y() << ',' << mean_acce.z()
      << ',' << mean_gyro.x() << ',' << mean_gyro.y() << ',' << mean_gyro.z()
      << ',' << measures_.imu.back().secs << ',' << g_gravity_norm << '\n';
  }
'''
TRACE=r'''
      // Map4 instrument: write original IMU-body and actual native world XYZ.
      // No recomputed deskew, no normalization, no modification to state/cloud.
      if (const char* dir = std::getenv("MAP4_NATIVE_TRACE_DIR")) {
        const auto ns = [](double t) -> int64_t {
          const auto sec = static_cast<int64_t>(std::floor(t));
          return sec * 1000000000LL + static_cast<uint32_t>((t - sec) * 1e9);
        };
        const auto root = std::filesystem::path(dir);
        static std::ofstream trace(root / "native-output.csv");
        static int64_t seq = 0, origin = -1, last_bin = -1;
        const int64_t t = ns(state.timestamp);
        if (origin < 0) origin = t;
        const int64_t bin = (t - origin) / 1000000000LL;
        const bool keep = bin > last_bin;
        const auto& body = *scan_undistort_full_;
        const auto xyz = [](const auto& cloud, const std::filesystem::path& path) {
          std::ofstream out(path, std::ios::binary);
          for (const auto& p : cloud.points) {
            const float v[3] = {p.x, p.y, p.z};
            out.write(reinterpret_cast<const char*>(v), sizeof(v));
          }
          if (!out) throw std::runtime_error("Map4 trace write failed");
        };
        if (keep) {
          xyz(body, root / ("body-" + std::to_string(seq) + ".xyz"));
          xyz(*world_pc, root / ("world-" + std::to_string(seq) + ".xyz"));
          last_bin = bin;
        }
        const auto sys = kf_->GetSysState();
        size_t tail = 0, before = 0;
        const auto start = measures_.lidar.start_time;
        for (const auto& p : measures_.lidar.pc->points) {
          const double tpt = start + p.offset_time;
          if (tpt > propagate_states_.back().time) ++tail;
          if (tpt < propagate_states_.front().time) ++before;
        }
        trace << std::setprecision(17) << seq << ',' << bin << ',' << keep
          << ',' << t << ',' << ns(start) << ',' << ns(measures_.lidar.end_time)
          << ',' << measures_.imu.size()
          << ',' << (measures_.imu.empty() ? -1LL : ns(measures_.imu.front().secs))
          << ',' << (measures_.imu.empty() ? -1LL : ns(measures_.imu.back().secs))
          << ',' << ns(propagate_states_.front().time)
          << ',' << ns(propagate_states_.back().time)
          << ',' << body.size() << ',' << tail << ',' << before;
        for (int i=0; i<3; ++i) for (int j=0; j<3; ++j) trace << ',' << transformation(i,j);
        for (int i=0; i<3; ++i) trace << ',' << transformation(i,3);
        for (int i=0; i<3; ++i) trace << ',' << state.v[i];
        for (int i=0; i<3; ++i) trace << ',' << sys.bg[i];
        for (int i=0; i<3; ++i) trace << ',' << sys.ba[i];
        trace << '\n'; trace.flush();
        if (!trace) throw std::runtime_error("Map4 trace receipt write failed");
        ++seq;
      }
'''
def patch(src):
    assert blob(src)==BLOB,blob(src)
    s=src.decode()
    s=one(s,'#include <cmath>','#include <cmath>\n#include <cstdlib>\n#include <cstdint>\n#include <fstream>\n#include <iomanip>\n#include <stdexcept>')
    s=one(s,'  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), static_cast<float>(scale), ref_gravity);',INIT+'  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), static_cast<float>(scale), ref_gravity);')
    s=one(s,'      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);\n      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);',
      '      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);\n      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);'+TRACE)
    return s.encode()
if __name__=='__main__':
    src,out=map(Path,sys.argv[1:]);p=src/SOURCE;b=p.read_bytes();v=patch(b);p.write_bytes(v)
    out.mkdir(exist_ok=True,parents=True)
    (out/'instrument.json').write_text(json.dumps(dict(source=SOURCE,upstream_blob=BLOB,patched_blob=blob(v),source_sha256=hashlib.sha256(b).hexdigest(),patched_sha256=hashlib.sha256(v).hexdigest(),estimator_changes=False,trace_only=True),indent=2)+'\n')
