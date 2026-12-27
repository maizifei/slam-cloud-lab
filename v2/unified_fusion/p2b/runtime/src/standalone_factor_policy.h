#pragma once
#include <cmath>
namespace unified_fusion {
// Independent quantities: Hz is measurement cadence; sigma cap is in metres.
// 10m restores the previous adapter's explicit HF absolute-position gate, not a tuned measurement noise.
constexpr double kStandaloneDefaultSigmaCapM=10.;
constexpr double kAbsoluteAssociationBudgetS=.025;
inline bool standaloneFactorSigmaAccepted(double x,double y,double z,double cap){
  return std::isfinite(cap)&&cap>0.&&std::isfinite(x)&&std::isfinite(y)&&std::isfinite(z)&&
         x>0.&&y>0.&&z>0.&&x<=cap&&y<=cap&&z<=cap;
}
// No graph state exists earlier than the recorded first state. This is a
// startup admission disposition, never a change to the strict HF association budget.
inline bool standaloneBeforeGraphSupport(double epoch,double first){
  return std::isfinite(epoch)&&std::isfinite(first)&&first>=0.&&
         first>epoch&&first-epoch>kAbsoluteAssociationBudgetS;
}
}
