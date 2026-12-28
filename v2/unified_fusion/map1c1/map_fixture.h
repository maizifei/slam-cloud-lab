#pragma once
#include "absolute_source_contract.h"
#include <array>
#include <limits>
namespace unified_fusion::map1c1 {
using namespace unified_fusion::map1;
using V6=Eigen::Matrix<double,6,1>;
inline Pose fixtureBinding(){
  Pose T=Pose::Identity();
  T.linear()=Eigen::AngleAxisd(.35,Vec::UnitZ()).toRotationMatrix();
  T.translation()=Vec(12.,-7.,2.);return T;
}
inline Certificate fixtureCertificate(){
  // Fabricated IDs ONLY for this test. Never accepted as a production registration certificate.
  return {"synthetic-fixed-v1","map","hf_world","synthetic-map-v1","fixture-only",
          {"prescribed-transform"},{"synthetic-observation-check"},true,true};
}
inline bool sigma(const std::array<double,36>& c,V6& s){
  // This narrow test only supports independent, isotropic position and rotation
  // blocks (ROS order p,r; HF order r,p). Never discard unknown cross covariance.
  for(int i=0;i<6;++i)for(int j=0;j<6;++j)
    if(!std::isfinite(c[6*i+j]) || (i!=j && std::abs(c[6*i+j])>1e-12))return false;
  for(int i=0;i<6;++i)if(c[7*i]<=0.)return false;
  if(std::abs(c[0]-c[7])>1e-12 || std::abs(c[0]-c[14])>1e-12 ||
     std::abs(c[21]-c[28])>1e-12 || std::abs(c[21]-c[35])>1e-12)return false;
  const double p=std::sqrt(c[0]),r=std::sqrt(c[21]);
  if(p<.01||p>1.||r<.01||r>.5)return false;
  s << r,r,r,p,p,p;return true;
}
inline bool plausible(const Pose& pred,const Pose& meas){
  return (pred.translation()-meas.translation()).norm()<=.75 &&
      Eigen::AngleAxisd(pred.linear().transpose()*meas.linear()).angle()<=.3;
}
}
