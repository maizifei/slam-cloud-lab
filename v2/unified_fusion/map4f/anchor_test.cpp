#include "recorded_anchor.h"
#include <cassert>
#include <iostream>
using namespace unified_fusion::map1c2m;
template<class F> void rejected(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(){
  RecordedAnchor legacy;assert(legacy.bootEpoch()==boot_ns&&legacy.approvalEpoch()==approval_ns);
  const int64_t t=1787732221497510685LL,z=t+300000000LL;
  const std::string id(64,'a'),map(64,'b');
  const auto P=Pose::Identity();std::vector<std::string> checks={"obs:1","obs:2","obs:3"};
  RecordedAnchor a;
  rejected([&]{a.configureDiagnostic(t,z,"bad",map,"seed",checks);});
  rejected([&]{a.configureDiagnostic(t,z,id,map,"obs:1",checks);});
  rejected([&]{a.configureDiagnostic(t,z,id,map,"seed",{"x","x","y"});});
  rejected([&]{a.configureDiagnostic(t,t,id,map,"seed",checks);});
  a.configureDiagnostic(t,z,id,map,"seed",checks);
  rejected([&]{a.configureDiagnostic(t,z,id,map,"seed",checks);});
  assert(a.bootEpoch()==t&&a.approvalEpoch()==z);
  assert(!a.capture(seconds(t)-.1,P,seconds(t)+.1,P));
  assert(a.capture(seconds(t)-.02,P,seconds(t)+.02,P));
  assert(!a.receive(boot_ns,seconds(z),P));
  assert(!a.receive(t,seconds(z)-.3,P));
  assert(a.receive(t,seconds(z),P));assert(!a.receive(t,seconds(z),P));
  WorldBindings w("hf_world");assert(!a.bind(seconds(z)-.01,w));
  assert(a.bind(seconds(z)+.01,w));assert(!a.bind(seconds(z)+.02,w));
  assert(w.map()->certificate.id==id&&w.map()->certificate.asset==map);
  assert(w.map()->certificate.datum=="dataset-diagnostic-known-seed");assert(w.map()->T_FW.matrix().isIdentity());
  std::cout<<"diagnostic anchor contract passed; legacy default unchanged\n";
}
