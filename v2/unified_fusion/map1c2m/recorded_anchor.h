#pragma once
#include "absolute_source_contract.h"
#include <cstdint>
#include <cstring>
namespace unified_fusion::map1c2m {
using namespace unified_fusion::map1;
constexpr const char* asset="cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5";
constexpr const char* b1_report="41a327a965ae63fd3bdca12609200f28e5105e6b58eca5c74a06c2ddd9d97d81";
constexpr int64_t boot_ns=1764590372779548168LL, approval_ns=1764590393363923200LL;
inline double seconds(int64_t n){return double(n)*1e-9;}
inline Certificate certificate(){
  // Geometry-qualified B1 record, deliberately not a production or absolute-accuracy certificate.
  return {b1_report,"map","hf_world",asset,"recorded-geometry-only",
    {"scan-0000.pcd","scan-0001.pcd","scan-0002.pcd","scan-0003.pcd","scan-0004.pcd"},
    {"scan-0005.pcd","scan-0006.pcd","scan-0007.pcd","scan-0008.pcd","scan-0009.pcd","scan-0010.pcd","scan-0011.pcd","scan-0012.pcd","scan-0013.pcd","scan-0014.pcd"},true,true};
}
class RecordedAnchor {
 public:
  // Only an in-process bracket may be captured; no previous-run trajectory input.
  bool capture(double lo,const Pose& L,double hi,const Pose& H){
    const double t=seconds(boot_ns);
    if(w_||!std::isfinite(lo)||!std::isfinite(hi)||lo>t||hi<t||hi<=lo||hi-lo>.075)return false;
    validatePose(L);validatePose(H);
    const double a=(t-lo)/(hi-lo);
    Pose P=Pose::Identity();
    P.linear()=Eigen::Quaterniond(L.linear()).slerp(a,Eigen::Quaterniond(H.linear())).normalized().toRotationMatrix();
    P.translation()=(1.-a)*L.translation()+a*H.translation();
    validatePose(P);w_=P;lo_=lo;hi_=hi;return true;
  }
  bool receive(int64_t stamp,double current,const Pose& M){
    // Allow bounded callback interleaving but never bind before recorded approval.
    if(z_||stamp!=boot_ns||!w_||!std::isfinite(current)||
       current<seconds(approval_ns)-.25||current>seconds(approval_ns)+.50)return false;
    validatePose(M);z_=M;return true;
  }
  bool bind(double now,WorldBindings& world){
    if(!z_||!w_||bound_||!std::isfinite(now)||now<seconds(approval_ns)||now>seconds(approval_ns)+.50)return false;
    world.anchorMap(*z_,*w_,certificate());bound_=true;return true;
  }
  bool captured()const{return bool(w_);}
  bool bound()const{return bound_;}
  const Pose& witness()const{return w_.value();}
  const Pose& measurement()const{return z_.value();}
  double lo()const{return lo_;}
  double hi()const{return hi_;}
 private:
  std::optional<Pose> w_,z_;
  double lo_=-1.,hi_=-1.;
  bool bound_=false;
};
}
