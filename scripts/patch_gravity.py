#!/usr/bin/env python3
"""Run8 ablations: original constant gravity estimation, fixed g, tighter initial g prior.
Fixed mode is an algebraically decoupled 15D update in the original 18D storage;
the unused gravity covariance block stays SPD to avoid singular matrix inversion.
Soft mode changes the initial covariance once, not repeated pseudo-measurements.
"""
from pathlib import Path
import sys
root=Path(sys.argv[1])/'src/super_lio'
def edit(p,a,b):
    s=p.read_text()
    assert s.count(a)==1,(p,a)
    p.write_text(s.replace(a,b))
h=root/'include/lio/ESKF.h'
edit(h,'  Options options_;','  Options options_;\n  bool fixedGravity_ = false;')
p=root/'src/lio/ESKF.cpp'
edit(p,'#include "lio/ESKF.h"','#include "lio/ESKF.h"\n#include <cstdlib>\n#include <string>\n#include <fstream>\n#include <iomanip>\n#include <stdexcept>')
edit(p,'  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * M3::Identity();   // r',
'''  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * M3::Identity();   // r
  const char* modeEnv = std::getenv("HF_GRAVITY_MODE");
  const std::string mode = modeEnv ? modeEnv : "baseline";
  fixedGravity_ = (mode == "fixed");
  if (mode == "soft" || mode == "soft_strong") {
    const double sigma = mode == "soft" ? 0.003 : 0.001; // m/s^2 component prior std
    P_.template block<3,3>(15,15) = sigma*sigma*M3::Identity();
  } else if (mode != "baseline" && !fixedGravity_) {
    throw std::runtime_error("unknown HF_GRAVITY_MODE");
  }
''')
edit(p,'  g_ += dx_.template block<3, 1>(15, 0);\n  g_ = g_gravity_norm * (g_.normalized());',
'''  if (!fixedGravity_) {
    g_ += dx_.template block<3, 1>(15, 0);
    g_ = g_gravity_norm * (g_.normalized());
  }''')
edit(p,'  f_x.template block<3, 3>(6, 15) = M3::Identity() * dt;',
       '  if (!fixedGravity_) f_x.template block<3, 3>(6, 15) = M3::Identity() * dt;')
edit(p,'    dx_ = Qk * b + (K_x - M18::Identity()) * dx_prior;','''    dx_ = Qk * b + (K_x - M18::Identity()) * dx_prior;
    if (fixedGravity_) dx_.template tail<3>().setZero();''')
edit(p,'  dx_.setZero();\n\n  last_obs_time_ = current_obs_time_;','''  if (fixedGravity_) {
    P_.template block<15,3>(0,15).setZero();
    P_.template block<3,15>(15,0).setZero();
  }
  // Log the actual filter state at scan time, including unobservable covariance directions.
  if (const char* output = std::getenv("HF_LIO_STATE_FILE")) {
    static std::ofstream log(output);
    static bool header = false;
    if (!log) throw std::runtime_error("cannot open HF_LIO_STATE_FILE");
    if (!header) {
      log << "timestamp,gx,gy,gz,bax,bay,baz,bgx,bgy,bgz,gvar_x,gvar_y,gvar_z,fixed\\n";
      header = true;
    }
    log << std::setprecision(17) << current_obs_time_;
    for (int i=0;i<3;++i) log << "," << g_(i);
    for (int i=0;i<3;++i) log << "," << ba_(i);
    for (int i=0;i<3;++i) log << "," << bg_(i);
    for (int i=0;i<3;++i) log << "," << (fixedGravity_ ? 0. : P_(15+i,15+i));
    log << "," << (fixedGravity_ ? 1 : 0) << "\\n";
  }
  dx_.setZero();

  last_obs_time_ = current_obs_time_;''')
