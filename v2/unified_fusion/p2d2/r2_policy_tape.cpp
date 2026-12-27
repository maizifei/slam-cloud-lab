#include "standalone_factor_policy.h"
#include <cassert>
#include <limits>
#include <iostream>
using namespace unified_fusion;
int main(){
  static_assert(kStandaloneDefaultSigmaCapM==10.&&kAbsoluteAssociationBudgetS==.025);
  assert(standaloneFactorSigmaAccepted(3.357,3.357,5.53,10.));
  assert(standaloneFactorSigmaAccepted(10.,10.,10.,10.));
  assert(!standaloneFactorSigmaAccepted(4.,4.,10.0001,10.));
  assert(!standaloneFactorSigmaAccepted(4.,4.,0.,10.));
  assert(!standaloneFactorSigmaAccepted(4.,4.,std::numeric_limits<double>::quiet_NaN(),10.));
  assert(!standaloneFactorSigmaAccepted(4.,4.,5.,1.));
  assert(standaloneBeforeGraphSupport(1772092980.081955194,1772092980.111582279));
  assert(!standaloneBeforeGraphSupport(1772092980.091955194,1772092980.111582279));
  assert(!standaloneBeforeGraphSupport(1772092980.181644917,1772092980.111582279));
  assert(!standaloneBeforeGraphSupport(1772092980.081955194,-1.));
  std::cout<<"R2 sigma units, startup support and 25ms budget tests PASS\n";
}
