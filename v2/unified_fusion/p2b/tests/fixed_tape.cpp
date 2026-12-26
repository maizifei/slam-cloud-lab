#include "compatibility_profile.h"
#include "hold_clock.h"
#include "fix_admission.h"
#include "hf_observation_capabilities.h"
#define rtk_quality frozen_native
#include "legacy_native_gate.h"
#undef rtk_quality
#define rtk_quality frozen_msn
#include "legacy_msn_gate.h"
#undef rtk_quality
#define rtk_quality frozen_i2nav
#include "legacy_i2nav_gate.h"
#undef rtk_quality
#define hold_clock frozen_hold
#include "legacy_native_hold.h"
#undef hold_clock
#include <cassert>
#include <iostream>
#include <map>
#include <type_traits>
using rtk_quality::V3;
using rtk_quality::M3;
using rtk_quality::M6;
void equal(double a,double b){assert((std::isinf(a)&&a==b)||std::abs(a-b)<=1e-12);}
template<class A,class B> void compare(const A&a,const B&b){
  assert(a.accept==b.accept && std::string_view(a.reason)==b.reason && std::string_view(a.state)==b.state);
  equal(a.scale,b.scale);equal(a.nis,b.nis);equal(a.bridge_error,b.bridge_error);
  equal(a.bridge_limit,b.bridge_limit);equal(a.relative_error,b.relative_error);
}
template<class OldGate,class OldMode,class OldCov>
void tape(OldGate old,OldMode recovery,const unified_fusion::CompatibilityProfile& p, OldCov covariance){
  old.mode=recovery;
  rtk_quality::Gate gate;gate.mode=rtk_quality::Mode::Recovery;gate.profile=p.quality;
  const V3 zero=V3::Zero();old.seed(1000.,zero,zero);gate.seed(1000.,zero,zero);
  std::map<std::string,int> counts;int observations=0;
  auto epoch=[&](double t,V3 z,V3 predicted,V3 odom){
    const M6 P=.1*M6::Identity();
    bool old_used=false,used=false;
    M3 S=rtk_quality::predictionCov(P,true,predicted,.02,std::max(0.,t-gate.last),&used);
    M3 O=covariance(P,true,predicted,.02,std::max(0.,t-old.last),&old_used);
    assert(used==old_used && (S-O).norm()<1e-12);
    const V3 raw(.04,.04,.08);S.diagonal()+=raw.cwiseProduct(raw);O.diagonal()+=raw.cwiseProduct(raw);
    auto a=old.evaluate(t,z,predicted,odom,O);
    auto b=gate.evaluate(t,z,predicted,odom,S);
    compare(a,b);
    assert(old.n==gate.n && old.anchor==gate.anchor && old.trusted==gate.trusted);
    equal(old.last,gate.last);equal(old.first,gate.first);equal(old.prev,gate.prev);equal(old.ramp_start,gate.ramp_start);
    assert((old.anchor_o-gate.anchor_o).norm()<1e-12 && (old.anchor_g-gate.anchor_g).norm()<1e-12);
    V3 old_sigma=raw;
    if(a.accept){old_sigma*=a.scale;if(std::string_view(a.reason)=="soft_recovery")old_sigma=old_sigma.cwiseMax(V3::Constant((z-predicted).norm()/3.));}
    assert((old_sigma-rtk_quality::effectiveSigma(raw,b,(z-predicted).norm())).norm()<1e-12);
    ++counts[b.reason];++observations;
  };
  const double dt=1./p.rate_hz;
  auto burst=[&](double t,V3 fix,V3 pred,V3 odom){for(int i=0;i<15;++i)epoch(t+i*dt,fix,pred,odom);};
  burst(1000.+dt,V3(.1,0,0),zero,zero);
  burst(1030.,V3(50,0,0),V3(6.,0,0),V3(6.,0,0)); // displaced false fixed
  burst(1060.,V3(6.,0,0),V3(2.,0,0),V3(6.,0,0));  // coherent but large innovation
  burst(1090.,V3(6.,0,0),V3(6.,0,0),V3(6.,0,0));
  assert(counts["innovation_pass"]>0 && counts["bridge_reject"]>0 && counts["recovery_window"]>0 && counts["soft_recovery"]>0 && counts["recovered"]>0);
  std::cout<<p.name<<": "<<observations<<" exact Gate/weight/state epochs";
  for(const auto& [name,n]:counts)std::cout<<" "<<name<<"="<<n;
  std::cout<<"\n";
}
int main(){
  using unified_fusion::select;
  auto fast=select("native_10hz",10.), slow=select("msn_1hz_legacy",1.), oem=select("i2nav_1hz_legacy",1.);
  assert(fast.continuity_s==.25 && fast.hold_outage_s==.5 && fast.healthy_state_s==.1 && fast.healthy_report_s==.3);
  assert(slow.continuity_s==1.5 && slow.hold_outage_s==1.5 && slow.healthy_state_s==1. && slow.healthy_report_s==1.2);
  for(const auto& [name,rate]:std::vector<std::pair<std::string,double>>{{"",10.},{"compat",10.},{"native_10hz",1.},{"msn_1hz_legacy",10.},{"i2nav_1hz_legacy",10.},{"native_10hz",0.}}){
    bool rejected=false;try{select(name,rate);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  }
  tape(frozen_native::Gate{},frozen_native::Mode::Recovery,fast,frozen_native::predictionCov);
  frozen_msn::Gate old;old.max_gap=1.5;old.max_step=1.5;old.recovery_window=2.;old.recovery_samples=3;
  tape(old,frozen_msn::Mode::Recovery,slow,frozen_msn::predictionCov);
  assert(oem.continuity_s==1.6 && oem.continuity_distance_m==8. && oem.factor_label=="OEM7_position");
  assert(oem.evidence==unified_fusion::FixEvidence::ValidStatusAndCovariance && oem.transport==unified_fusion::Transport::LegacyBestEffort);
  assert(fast.continuity_distance_m==2. && slow.continuity_distance_m==2. && fast.factor_label==slow.factor_label);
  frozen_i2nav::Gate i2;i2.nominal_period=1.;
  tape(i2,frozen_i2nav::Mode::Recovery,oem,frozen_i2nav::predictionCov);
  for(const auto* p:{&fast,&slow}){
    hold_clock::Clock c;c.outage_s=p->hold_outage_s;c.configure("raw_entry_trusted_exit",{});
    frozen_hold::Clock f;f.configure("raw_entry_trusted_exit",{});
    for(bool held:{false,true})for(double t:{10.,10.5,10.50001,11.,11.5,11.50001,12.}){
      bool expected=p==&fast?f.outage(t,10.,10.5,held):t-(held?10.:10.5)>1.5;
      assert(c.outage(t,10.,10.5,held)==expected);
    }
  }
  assert(rtk_quality::selfTest() && hold_clock::selfTest());
  using A=unified_fusion::FixAdmission;
  auto check=[&](int status,double lat,double lon,double alt,bool known,M3 C,bool locked,bool strict){
    auto got=unified_fusion::covarianceFix(status,lat,lon,alt,known,C,locked,strict);
    // Frozen historical input admission logic (no frequency inference or RTK claim).
    A expected=A::Accept;
    if(status<0 || !std::isfinite(lat)||!std::isfinite(lon)||!std::isfinite(alt)||std::abs(lat)>90||std::abs(lon)>180)
      expected=A::InvalidCoordinatesOrStatus;
    else if(!known||!C.allFinite())expected=A::UnknownOrNonfiniteCovariance;
    else {
      C=(.5*(C+C.transpose())).eval();Eigen::SelfAdjointEigenSolver<M3> eig(C);
      if(eig.info()!=Eigen::Success||eig.eigenvalues().minCoeff()<=0.||C(0,0)>25.||C(1,1)>25.||C(2,2)>100.)
        expected=A::CovarianceBoundOrNonpositive;
      else if(locked&&strict&&(C(0,0)>.25||C(1,1)>.25||C(2,2)>1.))expected=A::StrictPostLock;
    }
    assert(got==expected);return got;
  };
  M3 good=M3::Identity(),bad=good;bad(0,1)=bad(1,0)=2.;
  const double nan=std::numeric_limits<double>::quiet_NaN();
  assert(check(0,30,120,10,true,good,false,false)==A::Accept);
  assert(check(-1,30,120,10,true,good,false,false)==A::InvalidCoordinatesOrStatus);
  assert(check(0,91,120,10,true,good,false,false)==A::InvalidCoordinatesOrStatus);
  assert(check(0,90,180,10,true,good,false,false)==A::Accept);
  assert(check(0,30,120,nan,true,good,false,false)==A::InvalidCoordinatesOrStatus);
  assert(check(0,30,120,10,false,good,false,false)==A::UnknownOrNonfiniteCovariance);
  assert(check(0,30,120,10,true,bad,false,false)==A::CovarianceBoundOrNonpositive);
  bad=good;bad(2,2)=100.01;assert(check(0,30,120,10,true,bad,false,false)==A::CovarianceBoundOrNonpositive);
  bad(2,2)=nan;assert(check(0,30,120,10,true,bad,false,false)==A::UnknownOrNonfiniteCovariance);
  assert(check(0,30,120,10,true,good,true,true)==A::StrictPostLock);
  assert(check(0,30,120,10,true,good,false,true)==A::Accept);
  assert(check(0,30,120,10,true,good,true,false)==A::Accept);
  // API fields absent in the historical HF must reject requested non-default features.
  struct OldAPI{};OldAPI api;unified_fusion::setReferenceOptions(api,false,0.,false);
  for(int i=0;i<3;i++){bool reject=false;try{unified_fusion::setReferenceOptions(api,i==0,i==1?.1:0.,i==2);}catch(const std::runtime_error&){reject=true;}assert(reject);}
  struct NewAPI{bool gravityAlignedReferenceWalk=false,forceReferenceKeyframe=false;double referenceAlignmentPhaseShiftS=0.;};
  NewAPI newapi;unified_fusion::setReferenceOptions(newapi,true,.2,true);
  assert(newapi.gravityAlignedReferenceWalk && newapi.forceReferenceKeyframe && newapi.referenceAlignmentPhaseShiftS==.2);
  std::cout<<"Fixed tape PASS: three explicit profiles, 12 OEM7 admission boundaries and old/new HF API capability checks\n";
}
