#include "policy.hpp"
#include <cassert>
#include <cmath>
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
}
