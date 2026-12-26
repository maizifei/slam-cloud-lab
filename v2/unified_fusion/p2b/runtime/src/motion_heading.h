#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>

// Owned shared heading fitter. Legacy arithmetic/order is intentionally unchanged.
using V3 = Eigen::Vector3d;
struct Pair { double t; V3 w,e; double variance_xy=1.; };
struct Fit { double yaw=0, rmse=0, span=0; V3 trans=V3::Zero(); bool valid=false; double yaw_sigma=0.,effective_n=0.; };
inline Fit fit(const std::deque<Pair>& p,size_t b,size_t e) {
  Fit f; if(e-b<3) return f;
  V3 w=V3::Zero(),z=V3::Zero();
  for(size_t i=b;i<e;i++){w+=p[i].w;z+=p[i].e;}
  w/=double(e-b);z/=double(e-b); double a=0,c=0;
  for(size_t i=b;i<e;i++){
    V3 x=p[i].w-w,y=p[i].e-z; a+=x.head<2>().dot(y.head<2>()); c+=x.x()*y.y()-x.y()*y.x();
    f.span=std::max(f.span,(p[i].w-p[b].w).head<2>().norm());
  }
  if(std::hypot(a,c)<1e-8 || f.span<0.5) return f;
  f.yaw=std::atan2(c,a); auto R=Eigen::AngleAxisd(f.yaw,V3::UnitZ()).toRotationMatrix(); f.trans=z-R*w;
  double err=0;for(size_t i=b;i<e;i++) err+=(p[i].e-R*p[i].w-f.trans).head<2>().squaredNorm();
  f.rmse=std::sqrt(err/double(e-b)); f.valid=true; return f;
}
// Standalone diagnostic: scalar horizontal inverse variance, conservative 1 m
// sigma floor, observability proxy from weighted geometric leverage. This is
// not a calibrated uncertainty or a claim to detect coherent GNSS bias.
inline Fit weightedFit(const std::deque<Pair>& p,size_t b,size_t e) {
  Fit f; if(e-b<3) return f;
  V3 w=V3::Zero(),z=V3::Zero();double sw=0.,sw2=0.;
  auto weight=[](const Pair& x){return 1./std::max(1.,x.variance_xy);};
  for(size_t i=b;i<e;++i){
    if(!p[i].w.allFinite()||!p[i].e.allFinite()||!std::isfinite(p[i].variance_xy)||p[i].variance_xy<=0.)return f;
    double q=weight(p[i]);w+=q*p[i].w;z+=q*p[i].e;sw+=q;sw2+=q*q;
  }
  if(sw<=0.||sw2<=0.)return f;
  f.effective_n=sw*sw/sw2;if(f.effective_n<2.5)return f;
  w/=sw;z/=sw;double a=0.,c=0.,info=0.;
  for(size_t i=b;i<e;++i){
    double q=weight(p[i]);V3 x=p[i].w-w,y=p[i].e-z;
    a+=q*x.head<2>().dot(y.head<2>());c+=q*(x.x()*y.y()-x.y()*y.x());
    info+=q*x.head<2>().squaredNorm();f.span=std::max(f.span,(p[i].w-p[b].w).head<2>().norm());
  }
  if(info<=1e-8||std::hypot(a,c)<1e-8||f.span<.5)return f;
  f.yaw=std::atan2(c,a);auto R=Eigen::AngleAxisd(f.yaw,V3::UnitZ()).toRotationMatrix();f.trans=z-R*w;
  double err=0.;for(size_t i=b;i<e;++i)err+=weight(p[i])*(p[i].e-R*p[i].w-f.trans).head<2>().squaredNorm();
  f.rmse=std::sqrt(err/sw);f.yaw_sigma=std::sqrt(std::max(1.,err/std::max(1.,2.*f.effective_n-3.))/info);
  f.valid=std::isfinite(f.yaw_sigma)&&f.yaw_sigma<=.17453292519943295; // 10 deg proxy for every window
  return f;
}
