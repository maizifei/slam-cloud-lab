#include "causal_covariance_history.h"
#include <cassert>
#include <iostream>
int main(){
  unified_fusion::CausalCovarianceHistory<int> h;
  assert(!h.select(100.));
  assert(h.push(99.96,99.98,1));
  assert(h.push(100.06,100.08,2)); // latest is future relative to fix
  const auto* s=h.select(100.);assert(s&&s->cov==1);
  assert(h.select(100.09)->cov==2);
  assert(!h.push(100.04,100.10,3)); // nonmonotonic state
  assert(!h.push(100.2,100.11,3)); // state cannot follow report
  assert(h.push(100.12,100.15,3));
  assert(h.select(100.13)->cov==2); // report after observation forbidden
  assert(!h.select(102.13)); // stale
  assert(!h.select(98.));
  for(int i=0;i<1000;++i)assert(h.push(103.+i*.005,103.+i*.005,4));
  assert(h.size()<=512);
  std::cout<<"causal covariance tape passed future-state, future-report, reordered, stale and bounded-history cases\n";
}
