#include "recorded_anchor.h"
#include <cassert>
#include <iostream>
using namespace unified_fusion::map1c2m;
int main(){
  RecordedAnchor a; WorldBindings w("hf_world");
  Pose L=Pose::Identity(),H=Pose::Identity(),M=Pose::Identity();
  H.translation()<<.4,0,0; H.linear()=Eigen::AngleAxisd(.2,Vec::UnitZ()).toRotationMatrix();
  M.translation()<<9.,8.,7.; M.linear()=Eigen::AngleAxisd(.5,Vec::UnitZ()).toRotationMatrix();
  const auto t=seconds(boot_ns),d=seconds(approval_ns);
  assert(!a.bind(d,w)&&!a.receive(boot_ns,d,M));
  assert(!a.capture(t-.1,L,t+.01,H));
  assert(a.capture(t-.02,L,t+.02,H)&&!a.capture(t-.02,L,t+.02,H));
  assert(std::abs(a.witness().translation().x()-.2)<1e-5);
  assert(!a.receive(boot_ns+1,d,M)&&!a.receive(boot_ns,d-1.,M));
  assert(a.receive(boot_ns,d-.01,M)&&!a.receive(boot_ns,d,M));
  assert(!a.bind(d-.001,w)&&a.bind(d,w)&&!a.bind(d+.1,w));
  assert((w.map()->T_FW*a.witness()).matrix().isApprox(M.matrix(),1e-10));
  assert(w.mapObservationInWorld(M).matrix().isApprox(a.witness().matrix(),1e-10));
  std::cout<<"recorded anchor bracket, epoch, delay, write-once and closure passed\n";
}
