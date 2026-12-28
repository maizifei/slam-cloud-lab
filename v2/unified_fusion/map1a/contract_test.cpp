#include "absolute_source_contract.h"
#include <cassert>
#include <iostream>
using namespace unified_fusion::map1;
Pose tf(double yaw,double pitch,Vec p) {
  Pose t=Pose::Identity();
  t.linear()=(Eigen::AngleAxisd(yaw,Vec::UnitZ())*Eigen::AngleAxisd(pitch,Vec::UnitY())).toRotationMatrix();
  t.translation()=p;return t;
}
Certificate cert(std::string target) {
  return {"cert-"+target,target,"run-a","map-v1","fixed-datum",{"fit1","fit2"},{"val1","val2"},true,true};
}
template<class Fn> void reject(Fn f) {bool seen=false;try{f();}catch(const std::exception&){seen=true;}assert(seen);}
bool eq(const Pose&a,const Pose&b){return (a.matrix()-b.matrix()).norm()<1e-9;}
int main(){
  SourceFlags defaults;assert(defaults.gnss&&!defaults.map);defaults.requireExecutable();
  SourceFlags alloff{false,false};alloff.requireExecutable();
  reject([]{SourceFlags{true,true}.requireExecutable();});
  const Pose T_WI=tf(.45,.2,Vec(1,2,3)),T_MW=tf(-.5,.05,Vec(12,23,34)),T_EM=tf(.8,-.1,Vec(50,-4,8)),T_EW=T_EM*T_MW;
  WorldBindings m("run-a");assert(!m.map()&&!m.enu());
  reject([&]{m.mapObservationInWorld(T_MW*T_WI);});
  auto invalid=cert("map");invalid.validation.insert("fit1");
  reject([&]{m.anchorMap(T_MW*T_WI,T_WI,invalid);});
  invalid=cert("map");invalid.full_se3=false;reject([&]{m.anchorMap(T_MW*T_WI,T_WI,invalid);});
  invalid=cert("map");invalid.world="other";reject([&]{m.anchorMap(T_MW*T_WI,T_WI,invalid);});
  m.anchorMap(T_MW*T_WI,T_WI,cert("map"));
  assert(eq(m.map()->T_FW,T_MW)&&!m.enu());
  assert(eq(m.mapObservationInWorld(T_MW*T_WI),T_WI));
  reject([&]{m.anchorENU(T_EW,cert("enu"));});
  invalid=cert("enu_from_map");invalid.asset="different";
  reject([&]{m.deriveENU(T_EM,invalid);});
  m.deriveENU(T_EM,cert("enu_from_map"));assert(eq(m.enu()->T_FW,T_EW));
  reject([&]{m.deriveENU(T_EM,cert("enu_from_map"));});
  WorldBindings e("run-a");e.anchorENU(T_EW,cert("enu"));assert(!e.map());
  invalid=cert("map_from_enu");invalid.datum="another";
  reject([&]{e.deriveMap(T_EM,invalid);});
  e.deriveMap(T_EM,cert("map_from_enu"));assert(eq(e.map()->T_FW,T_MW));
  const Vec l(.54,0,-.01),a=WorldBindings::predictedAntenna(T_WI,l);
  assert((e.antennaObservationInWorld(T_EW*a)-a).norm()<1e-9);
  Mat C=Vec(1,2,4).asDiagonal();const Mat W=e.gnssCovarianceInWorld(C);
  assert((T_EW.linear()*W*T_EW.linear().transpose()-C).norm()<1e-9);
  reject([&]{e.gnssCovarianceInWorld(-C);});
  const Pose T_IB=tf(.1,0,Vec(.05,0,-.12)),T_OB=tf(-.2,.1,Vec(4,-5,6));
  auto t=WorldBindings::globalToOdom(*e.map(),T_WI,T_IB,T_OB);
  assert(eq(t*T_OB,T_MW*T_WI*T_IB));
  std::cout<<"Map-1A source flags, write-once W, independent registration IDs, map-first/ENU-first, lever, SPD covariance and TF closure PASS\n";
}
