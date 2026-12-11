#pragma once
#include <algorithm>
#include <cmath>
namespace vertical_weight {
// An experimental scalar Huber IRLS multiplier on GNSS vertical sigma only.
// This is a robustness heuristic against the already-aligned LIO prediction,
// NOT a covariance-consistent independent innovation or an extra factor.
inline bool validModel(double fix_t,double state_t,double report_t,double now_t,double lio_age) {
  return std::isfinite(fix_t) && std::isfinite(state_t) && std::isfinite(report_t) &&
         std::isfinite(now_t) && std::isfinite(lio_age) && state_t>0. &&
         fix_t>=state_t && fix_t-state_t<=.5 && report_t>=state_t &&
         report_t<=now_t && lio_age>=0. && lio_age<=.2;
}
inline double sigmaMultiplier(bool enabled,bool normal_trusted,bool valid,double residual_z,double sigma_z) {
  if(!enabled || !normal_trusted || !valid || !std::isfinite(residual_z) ||
     !std::isfinite(sigma_z) || sigma_z<=0.) return 1.;
  return std::sqrt(std::clamp(std::abs(residual_z)/(1.345*sigma_z),1.,9.));
}
inline bool selfTest() {
  if(!validModel(10.,9.8,9.9,10.02,.05) || validModel(10.,10.01,10.02,10.03,.05) ||
     validModel(10.,9.4,9.9,10.02,.05) || validModel(10.,9.8,10.03,10.02,.05) ||
     validModel(10.,9.8,9.9,10.02,.201))return false;
  if(sigmaMultiplier(false,true,true,1.,.06)!=1. || sigmaMultiplier(true,false,true,1.,.06)!=1. ||
     sigmaMultiplier(true,true,false,1.,.06)!=1. || sigmaMultiplier(true,true,true,.02,.06)!=1.)return false;
  const double scale=sigmaMultiplier(true,true,true,-.20,.06);
  return std::abs(scale*scale-.20/(1.345*.06))<1e-12 &&
         scale==sigmaMultiplier(true,true,true,.20,.06) &&
         sigmaMultiplier(true,true,true,10.,.06)==3.;
}
}
