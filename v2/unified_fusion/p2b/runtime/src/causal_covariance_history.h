#pragma once
#include <deque>
#include <cmath>
#include <cstddef>
namespace unified_fusion {
// Availability is report epoch, not merely the epoch of the optimized state.
// Only an already observed report at or before the GNSS measurement can qualify.
// Bounded sensor-time history; no waiting on optimizer, no future-report lookahead.
template<class Cov> class CausalCovarianceHistory {
 public:
  struct Sample { double state_t, report_t; Cov cov; };
  bool push(double state_t,double report_t,const Cov& cov){
    if(!std::isfinite(state_t)||!std::isfinite(report_t)||state_t>report_t||
       (!samples_.empty()&&(state_t<=samples_.back().state_t||report_t<samples_.back().report_t)))return false;
    samples_.push_back({state_t,report_t,cov});
    while(samples_.size()>512||report_t-samples_.front().report_t>3.)samples_.pop_front();
    return true;
  }
  const Sample* select(double t)const{
    if(!std::isfinite(t))return nullptr;
    for(auto i=samples_.rbegin();i!=samples_.rend();++i){
      if(i->report_t>t||i->state_t>t)continue;
      if(t-i->state_t>2.)return nullptr;
      return &*i;
    }
    return nullptr;
  }
  std::size_t size()const{return samples_.size();}
 private: std::deque<Sample> samples_;
};
}
