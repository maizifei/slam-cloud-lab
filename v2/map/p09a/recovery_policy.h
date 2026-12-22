#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
struct RecoveryDecision { bool accept; double scale; const char* phase; int streak; };
class RecoveryPolicy {
  std::int64_t gap_,confirm_gap_,last_=0,ramp_begin_=0;
  int confirm_,streak_=0; double initial_,duration_; bool acquiring_=false,ramping_=false;
 public:
  RecoveryPolicy(std::int64_t gap,std::int64_t confirm_gap,int confirm,double scale,double duration)
      :gap_(gap),confirm_gap_(confirm_gap),confirm_(confirm),initial_(scale),duration_(duration){
    if(!(gap_>confirm_gap_&&confirm_gap_>0&&confirm_>=1&&initial_>=1.&&duration_>=0.&&std::isfinite(initial_)&&std::isfinite(duration_)))throw std::runtime_error("bad recovery policy");
    if(confirm_==1&&(initial_!=1.||duration_!=0.))throw std::runtime_error("nominal policy");
  }
  RecoveryDecision observe(std::int64_t ns){
    if(ns<=0||ns<=last_)throw std::runtime_error("nonmonotonic GNSS input");
    const auto dt=last_?ns-last_:0;last_=ns;
    // Only elapsed source-time and arrived qualified fixes enter the state machine.
    if(confirm_==1)return {true,1.,"nominal",0};
    if(dt>gap_||((acquiring_||ramping_)&&dt>confirm_gap_)){acquiring_=true;ramping_=false;streak_=0;}
    if(acquiring_){
      ++streak_;
      if(streak_<confirm_)return {false,initial_,"confirm",streak_};
      acquiring_=false;ramping_=true;ramp_begin_=ns;
    }
    if(ramping_){
      const double elapsed=(ns-ramp_begin_)*1.e-9;
      if(elapsed>=duration_){ramping_=false;streak_=0;return {true,1.,"normal",0};}
      // Geometric decay of sigma (not variance). Retain exact measurement and original robust kernel.
      const double scale=std::exp(std::log(initial_)*(1.-elapsed/duration_));
      return {true,scale,"ramp",streak_};
    }
    return {true,1.,"normal",0};
  }
};
