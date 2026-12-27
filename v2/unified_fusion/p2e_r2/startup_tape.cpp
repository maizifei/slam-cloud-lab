#include "startup_lio_gate.h"
#include <cassert>
#include <iostream>
int main(){
  using unified_fusion::StartupLioGate;
  StartupLioGate g;
  const double t=1745721019.399167299;
  assert(!g.ready(t));
  g.observe(0,1745721019.3092964);
  assert(!g.ready(t));
  g.observe(1,1745721019.389294624);
  assert(!g.ready(t));
  g.observe(1,1745721019.404);
  assert(g.ready(t));assert(g.witness(t)==1745721019.389294624);
  g.observe(2,1745721019.414);
  assert(g.ready(t));assert(g.witness(t)==1745721019.389294624);
  StartupLioGate h;h.observe(0,10.);h.observe(1,10.01);
  assert(h.ready(10.));assert(!h.ready(10.02));
  h.observe(1,10.02);assert(h.ready(10.02));
  h.observe(2,10.10);assert(!h.ready(10.04));
  h.observe(2,10.60);assert(h.overdue(10.04));
  bool caught=false;try{h.observe(1,10.61);}catch(const std::runtime_error&){caught=true;}assert(caught);
  std::cout<<"startup graph-key witness: failed epoch, future observation, adjacent key, healthy epoch, gap and deadline pass\n";
}
