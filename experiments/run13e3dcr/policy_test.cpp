#include "policy.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
int main(){
  dc::Gate g(3,true);
  assert(!g.step(1,true,0,0,.02).use);
  assert(!g.step(2,true,0,0,.02).use);
  assert(!g.step(3,true,1.,0,.02).use);
  for(int t=4;t<15;t++)assert(!g.step(t,true,1.,0,.02).use);
  assert(!g.step(15,true,0,0,.02).use);
  assert(!g.step(16,true,0,0,.02).use);
  auto d=g.step(18,true,0,0,.02);assert(d.use&&std::abs(d.sigma-.08)<1e-12);
  d=g.step(19,true,0,0,.02);assert(d.use&&std::abs(d.sigma-.04)<1e-12);
  d=g.step(20,true,0,0,.02);assert(d.use&&std::abs(d.sigma-.02)<1e-12);
  assert(!g.step(24,true,0,0,.02).use); // break due to stale candidate
  assert(!g.step(25,false,0,0,.02).use);
  dc::Gate boundary(2,false);
  assert(!boundary.step(1,true,dc::pi-.01,-dc::pi+.01,.02).use);
  assert(boundary.step(2,true,dc::pi-.01,-dc::pi+.01,.02).use);
  // Actual failing D-C scenario: raw sigma=2deg; first admitted factor is 8deg.
  dc::Gate ramp(2,true);
  const double two=2.*dc::pi/180.;
  assert(!ramp.step(1,true,0,0,two).use);
  auto f=ramp.step(2,true,0,0,two);
  assert(f.use&&f.sigma>dc::factorSigmaLimit(false)&&f.sigma<=dc::factorSigmaLimit(true));
  assert(std::abs(f.sigma-4*two)<1e-12);
  auto bad=ramp.step(3,true,0,0,.100001);
  assert(!bad.use&&std::strcmp(bad.status,"sigma_rejected")==0);
  assert(!ramp.step(4,true,0,0,std::numeric_limits<double>::quiet_NaN()).use);
  assert(!ramp.step(5,true,0,0,0.).use);
  assert(!ramp.step(6,true,0,0,.1).use);
  f=ramp.step(7,true,0,0,.1);
  assert(f.use&&std::abs(f.sigma-dc::factorSigmaLimit(true))<1e-12);
  // Default raw max unchanged; non-ramp controls cannot opt into the bigger cap.
  assert(dc::factorSigmaLimit(false)==.1);
}
