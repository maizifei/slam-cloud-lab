"""Recorded experimental initializer-only diagnostic patch; no registration changes."""
from pathlib import Path
import sys
def patch(mode,root):
    if mode=='S2':
        p=root/'src/core/lio/imu_processing.hpp'
        loc='    init_state.bg_ = mean_gyr_;'
        repl='''    Vec3d e06_init_bias = mean_gyr_;
    if (const char* v = std::getenv("E06_DIAG_GYRO_BIAS")) {
        std::istringstream in(v);
        double x,y,z; std::string extra;
        if (!(in >> x >> y >> z) || (in >> extra) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            throw std::runtime_error("invalid E06_DIAG_GYRO_BIAS");
        e06_init_bias = Vec3d(x,y,z);
        if (e06_init_bias.norm() >= 0.05) throw std::runtime_error("E06 prefix gyro bias gate");
        LOG(INFO) << "E06_INIT_GYRO_BIAS_OVERRIDE native=" << mean_gyr_.transpose() << " applied=" << e06_init_bias.transpose();
    }
    init_state.bg_ = e06_init_bias;'''
        marker='#include <glog/logging.h>'
    elif mode=='S3':
        p=root/'src/super_lio/src/lio/super_lio_reloc.cpp'
        loc='  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), static_cast<float>(scale), ref_gravity);'
        repl='''  V3 e06_init_bias = mean_gyro;
  if (const char* v = std::getenv("E06_DIAG_GYRO_BIAS")) {
    std::istringstream in(v);
    double x,y,z; std::string extra;
    if (!(in >> x >> y >> z) || (in >> extra) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      throw std::runtime_error("invalid E06_DIAG_GYRO_BIAS");
    e06_init_bias = V3(static_cast<scalar>(x),static_cast<scalar>(y),static_cast<scalar>(z));
    if (e06_init_bias.norm() >= 0.05) throw std::runtime_error("E06 prefix gyro bias gate");
    LOG(INFO) << "E06_INIT_GYRO_BIAS_OVERRIDE native=" << mean_gyro.transpose() << " applied=" << e06_init_bias.transpose();
  }
  kf_->SetInitialConditions(options, e06_init_bias, V3::Zero(), static_cast<float>(scale), ref_gravity);'''
        marker='#include <cmath>'
    else:raise ValueError(mode)
    s=p.read_text()
    assert s.count(loc)==1 and s.count(marker)==1
    s=s.replace(marker,marker+'\n#include <cstdlib>\n#include <sstream>\n#include <stdexcept>\n#include <string>',1).replace(loc,repl,1)
    p.write_text(s);print('One native initializer bias assignment patched:',p)
if __name__=='__main__':patch(sys.argv[1],Path(sys.argv[2]))
