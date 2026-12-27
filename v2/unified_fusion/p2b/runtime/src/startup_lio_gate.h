#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace unified_fusion {
// Startup-only witness observed after IMU callback creates a real key.
// The HF strict lookup remains authoritative. No synthetic state or stamp retiming.
struct StartupLioGate {
  static constexpr double budget_s=.025;
  static constexpr double fail_bound_s=.5;
  uint64_t key=0,previous_key=0;
  double key_t=-1.,previous_t=-1.,state_t=-1.;
  bool seen=false,advanced=false,finished=false;
  void observe(uint64_t k,double t) {
    if(!std::isfinite(t)||t<state_t)throw std::runtime_error("nonmonotonic startup state");
    state_t=t;
    if(!seen){key=k;key_t=t;seen=true;}
    else if(k!=key){
      if(k<=key||t<=key_t)throw std::runtime_error("nonmonotonic startup graph key");
      previous_key=key;previous_t=key_t;key=k;key_t=t;advanced=true;
    }
  }
  double witness(double t) const {
    if(!advanced||state_t<t||!std::isfinite(t))return -1.;
    const double d=std::abs(key_t-t),prev=std::abs(previous_t-t);
    if(d<=budget_s&&d<=prev)return key_t;
    if(previous_t>=0.&&prev<=budget_s)return previous_t;
    return -1.;
  }
  bool ready(double t) const {return witness(t)>=0.;}
  bool overdue(double t) const {return seen&&state_t-t>fail_bound_s;}
};
}
