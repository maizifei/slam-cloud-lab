#pragma once
#include <cmath>
#include <algorithm>

namespace dc {
constexpr double pi=3.14159265358979323846;
// Raw quality threshold is unchanged. The larger ceiling authorizes deliberate
// covariance inflation only, never a raw low-quality observation.
constexpr double maxBaseSigma=0.1;
constexpr double maxRampScale=4.0;
inline double factorSigmaLimit(bool ramp){return maxBaseSigma*(ramp?maxRampScale:1.);}
inline bool validBaseSigma(double sigma){return std::isfinite(sigma)&&sigma>0.&&sigma<=maxBaseSigma;}
inline double wrap(double x){return std::remainder(x,2*pi);}
struct Decision {
  const char* status;
  double innovation, sigma;
  int streak, accepted_in_track;
  bool use;
};
class Gate {
  int n_, streak_=0, accepted_=0;
  bool ramp_, tracking_=false;
  double last_=-1.;
public:
  Gate(int n,bool ramp):n_(n),ramp_(ramp){}
  // Receiver quality and own-gauge yaw, plus independent causal rotation predictor.
  // Held-out measurements must not call this method.
  Decision step(double t, bool quality, double yaw, double predicted, double sigma){
    const double innovation=wrap(yaw-predicted);
    if(last_>=0 && t-last_>2.1){streak_=accepted_=0;tracking_=false;}
    last_=t;
    if(!quality || !validBaseSigma(sigma) || !std::isfinite(innovation) ||
       std::abs(innovation)>10.*pi/180.){
      streak_=accepted_=0;tracking_=false;
      return {!quality?"quality_rejected":!validBaseSigma(sigma)?"sigma_rejected":"innovation_rejected",innovation,0.,0,0,false};
    }
    ++streak_;
    if(!tracking_ && streak_<n_)return {"confirmation_wait",innovation,0.,streak_,0,false};
    tracking_=true;++accepted_;
    const double scale=ramp_?(accepted_==1?4.:accepted_==2?2.:1.):1.;
    return {"buffered",innovation,sigma*scale,streak_,accepted_,true};
  }
};
}
