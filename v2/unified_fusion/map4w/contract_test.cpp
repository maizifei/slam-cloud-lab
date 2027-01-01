#include "dataset_joint_contract.h"
#include <cassert>
#include <iostream>
namespace w=unified_fusion::map4w;
namespace j=unified_fusion::map1c3b;
using namespace unified_fusion::map1;
template<class F> void reject(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(){
  w::verifyReceipt(w::georef_id,w::tape_id);
  reject([]{w::verifyReceipt(j::georef_id,w::tape_id);});
  reject([]{w::verifyReceipt(w::georef_id,j::gnss_tape_id);});
  w::verifyAnchor(w::boot_ns,w::approval_ns,w::map_report,w::asset,w::seed_id,w::checks());
  reject([]{w::verifyAnchor(w::boot_ns+1,w::approval_ns,w::map_report,w::asset,w::seed_id,w::checks());});
  reject([]{w::verifyAnchor(w::boot_ns,w::approval_ns,w::map_report,j::georef_id,w::seed_id,w::checks());});
  auto bad=w::checks();bad[0]="bad";
  reject([&]{w::verifyAnchor(w::boot_ns,w::approval_ns,w::map_report,w::asset,w::seed_id,bad);});
  assert(j::fixedENUAt(w::origin(),w::origin()).norm()<1e-9);
  j::FixQueue q;q.configureDiagnostic(w::approval_ns,w::origin());
  reject([&]{q.configureDiagnostic(w::approval_ns,w::origin());});
  const auto n=w::approval_ns+100000000LL;const auto t=unified_fusion::map1c2m::seconds(n);
  auto c=j::covarianceENU();
  assert(q.offer(w::approval_ns,t,w::origin(),c,true)==j::Offer::Epoch);
  assert(q.offer(n,t,w::origin(),c,false)==j::Offer::Invalid);
  assert(q.offer(n,t,w::origin(),c,true)==j::Offer::Recovery);
  assert(q.offer(n+100000000LL,t+.1,w::origin(),c,true)==j::Offer::Recovery);
  assert(q.offer(n+200000000LL,t+.2,w::origin(),c,true)==j::Offer::Queued);
  assert(q.front().e.norm()<1e-9);assert(q.next(t+.29,false)==j::Next::Wait);
  assert(q.next(t+.29,true)==j::Next::Ready);
  WorldBindings b("hf_world");Pose M=Pose::Identity(),W=Pose::Identity();
  M.translation()<<1.,2.,3.;M.linear()=Eigen::AngleAxisd(.4,Vec::UnitZ()).toRotationMatrix();
  unified_fusion::map1c2m::RecordedAnchor anchor;
  anchor.configureDiagnostic(w::boot_ns,w::approval_ns,w::map_report,w::asset,w::seed_id,w::checks());
  const double tb=unified_fusion::map1c2m::seconds(w::boot_ns),ta=unified_fusion::map1c2m::seconds(w::approval_ns);
  assert(anchor.capture(tb-.02,W,tb+.02,W));assert(anchor.receive(w::boot_ns,ta,M));
  assert(anchor.bind(ta,b));w::deriveOnce(b);assert(b.enu()->T_FW.matrix().isApprox(M.matrix(),1e-10));
  reject([&]{w::deriveOnce(b);});assert(j::conservativeSigma(b,w::covarianceFloor(c)).isApprox(Vec(.5,.5,.75),1e-10));
  std::cout<<"Map4W exact dataset receipt, anchor, origin, queue, floor and write-once ENU tests passed\n";
}
