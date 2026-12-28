#include "map_fixture.h"
#include <cassert>
#include <iostream>
using namespace unified_fusion::map1c1;
int main(){
  WorldBindings w("hf_world");
  w.anchorMap(fixtureBinding(),Pose::Identity(),fixtureCertificate());
  Pose z=Pose::Identity();z.translation()=Vec(.2,.3,0.);
  assert((w.mapObservationInWorld(fixtureBinding()*z).matrix()-z.matrix()).norm()<1e-9);
  std::array<double,36> c{};V6 s;
  for(int i=0;i<6;++i)c[7*i]=i<3?.0025:.0009;
  assert(sigma(c,s)&&std::abs(s(0)-.03)<1e-12&&std::abs(s(3)-.05)<1e-12);
  c[1]=.0001;assert(!sigma(c,s));c[1]=0.;
  c[0]=.01;assert(!sigma(c,s));c[0]=.0025;
  c[21]=0.;assert(!sigma(c,s));
  assert(plausible(Pose::Identity(),z));z.translation().x()=5.;assert(!plausible(Pose::Identity(),z));
  std::cout<<"fixture fixed transform, covariance, innovation gate PASS\n";
}
