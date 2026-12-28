#pragma once
#include <cmath>
#include <stdexcept>
#include "startup_lio_gate.h"
namespace unified_fusion {
// Legacy zero-delay LIO: never submit a future observation. A deferred
// observation keeps its original timestamp and uses the original HF strict
// lookup exactly once, after a real observed key witnesses coverage.
struct FutureLioGate {
  static constexpr double bound_s=StartupLioGate::fail_bound_s;
  static bool defer(double t,double state_t,bool fifo_pending) {
    if(!std::isfinite(t)||!std::isfinite(state_t))throw std::runtime_error("nonfinite LIO watermark");
    if(state_t>=0. && t-state_t>bound_s)throw std::runtime_error("LIO ahead of graph beyond bound");
    return fifo_pending||state_t<t;
  }
  static double release(double t,const StartupLioGate& graph) {
    const double w=graph.witness(t);
    if(graph.overdue(t))throw std::runtime_error("deferred LIO graph readiness deadline");
    return w;
  }
};
}
