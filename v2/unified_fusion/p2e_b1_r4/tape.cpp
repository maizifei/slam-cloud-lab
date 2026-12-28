#include "future_lio_gate.h"
#include <cassert>
#include <iostream>
#include <vector>
using namespace unified_fusion;
template<class F> void throws(F f){bool yes=false;try{f();}catch(const std::runtime_error&){yes=true;}assert(yes);}
int main(){
  // Real failure shape: state watermark t0, two LIO epochs ahead.
  StartupLioGate g;g.observe(1,100.);g.observe(2,100.025);g.finished=true;
  assert(!FutureLioGate::defer(100.022,g.state_t,false));
  assert(FutureLioGate::defer(100.098,g.state_t,false));
  assert(FutureLioGate::defer(100.198,g.state_t,true));
  assert(FutureLioGate::release(100.098,g)<0.);
  g.observe(3,100.05);g.observe(4,100.075);
  assert(FutureLioGate::release(100.098,g)<0.);
  g.observe(5,100.1);assert(FutureLioGate::release(100.098,g)==100.1);
  assert(FutureLioGate::release(100.198,g)<0.);
  g.observe(6,100.125);g.observe(7,100.15);g.observe(8,100.175);g.observe(9,100.2);
  assert(FutureLioGate::release(100.198,g)==100.2);
  assert(FutureLioGate::defer(100.19,g.state_t,true)); // no leapfrog
  assert(!FutureLioGate::defer(100.2,g.state_t,false));
  throws([&]{FutureLioGate::defer(100.8,g.state_t,false);});
  throws([&]{FutureLioGate::defer(NAN,g.state_t,false);});
  g.observe(10,101.);throws([&]{FutureLioGate::release(100.25,g);});
  std::cout<<"future LIO watermark, two deferred epochs, FIFO, strict witness, fail bounds PASS\n";
}
