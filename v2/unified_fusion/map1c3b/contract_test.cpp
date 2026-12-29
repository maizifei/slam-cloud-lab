#include "joint_anchor_gnss.h"
#include <cassert>
#include <iostream>
using namespace unified_fusion::map1c3b;
template<class F> void rejects(F f){bool bad=false;try{f();}catch(const std::exception&){bad=true;}assert(bad);}
int main(){
  assert(select("off",true,false,false,false)==Mode::Off);
  assert(select("off",false,true,false,true)==Mode::Off);
  assert(select("off",false,true,true,false)==Mode::Off);
  assert(select("joint",true,true,false,true)==Mode::Joint);
  assert(select("anchor_only",true,false,false,false)==Mode::AnchorOnly);
  rejects([]{select("off",true,true,false,true);});
  rejects([]{select("joint",true,true,true,true);});
  rejects([]{select("joint",false,true,false,true);});
  rejects([]{select("joint",true,false,false,false);});
  rejects([]{select("anchor_only",true,true,false,true);});
  rejects([]{verifyReceipt("bad",gnss_tape_id);});
  rejects([]{verifyReceipt(georef_id,"bad");});verifyReceipt(georef_id,gnss_tape_id);
  WorldBindings w("hf_world");
  rejects([&]{deriveOnce(w);});
  Pose WI=Pose::Identity(),MI=Pose::Identity();
  WI.linear()=Eigen::AngleAxisd(.13,Vec::UnitX()).toRotationMatrix();
  WI.translation()<<2.,3.,4.;MI.linear()=Eigen::AngleAxisd(.8,Vec::UnitZ()).toRotationMatrix();
  MI.translation()<<3.,6.,.5;
  w.anchorMap(MI,WI,unified_fusion::map1c2m::certificate());deriveOnce(w);
  assert(w.enu()->T_FW.matrix().isApprox((physicalMapToENU()*MI*WI.inverse()).matrix(),1e-10));
  rejects([&]{deriveOnce(w);});
  rejects([&]{w.anchorMap(MI,WI,unified_fusion::map1c2m::certificate());});
  Vec expected=WI*antenna();
  assert(w.antennaObservationInWorld(w.enu()->T_FW*expected).isApprox(expected,1e-10));
  assert((expected-WI.translation()).norm()>.05);
  const Mat c=covarianceENU(),cw=w.gnssCovarianceInWorld(c);
  Vec s=conservativeSigma(w,c);Mat D=s.cwiseProduct(s).asDiagonal();
  assert(Eigen::SelfAdjointEigenSolver<Mat>(D-cw).eigenvalues().minCoeff()>-1e-12);
  assert(conservativeSigma(w,.04*Mat::Identity()).isApprox(Vec(.2,.2,.2),1e-10));
  rejects([&]{conservativeSigma(w,-Mat::Identity());});
  assert(fixedENU(origin()).norm()<1e-9);
  assert(fixedENU(Vec(48.863368333,9.326489816,343.862)).isApprox(Vec(-12.138758795178166,8.091432832520953,1.095983333574904),1e-7));
  FixQueue q;const int64_t n=1764590393400000000LL;const double t=unified_fusion::map1c2m::seconds(n);
  assert(q.offer(n-100000000,t,origin(),c,true)==Offer::Epoch);
  assert(q.offer(n,t,origin(),c,false)==Offer::Invalid);
  assert(q.offer(n,t,origin(),-c,true)==Offer::Invalid);
  assert(q.offer(n,t-1.,origin(),c,true)==Offer::OutsideSupport);
  assert(q.offer(n,t,origin(),c,true)==Offer::Recovery);
  assert(q.offer(n,t,origin(),c,true)==Offer::Duplicate);
  assert(q.offer(n+100000000,t+.1,origin(),c,true)==Offer::Recovery);
  assert(q.offer(n+200000000,t+.2,origin(),c,true)==Offer::Queued);
  assert(q.next(t+.29,false)==Next::Wait);
  assert(q.next(t+.25,true)==Next::Wait);
  assert(q.next(t+.29,true)==Next::Ready);
  assert(q.pop().ns==n+200000000&&q.size()==0);
  assert(q.offer(n+300000000,t+.3,origin(),c,true)==Offer::Queued);
  assert(q.next(t+.81,false)==Next::Expired&&q.pop().ns==n+300000000);
  assert(q.offer(n+1000000000,t+1.,origin(),c,true)==Offer::Recovery);
  assert(q.offer(n+1100000000,t+1.1,origin(),c,true)==Offer::Recovery);
  assert(q.offer(n+1200000000,t+1.2,origin(),c,true)==Offer::Queued);
  assert(q.next(t+1.254,true)==Next::Wait); // real tail: no synthetic IMU
  assert(q.pop().ns==n+1200000000);
  FixQueue full;for(int i=0;i<22;++i)full.offer(n+i*100000000LL,t+i*.1,origin(),c,true);
  assert(full.size()==capacity);
  assert(full.offer(n+2200000000LL,t+2.2,origin(),c,true)==Offer::Full);
  std::cout<<"C3 modes, receipt, write-once binding, ENU, lever, covariance, recovery, prebind, age, duplicates, full queue, tail passed\n";
}
