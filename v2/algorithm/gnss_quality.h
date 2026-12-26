#pragma once
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace rtk_quality {
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using M6 = Eigen::Matrix<double,6,6>;
inline M3 skew(const V3& v) {
  M3 m; m << 0.,-v.z(),v.y(),v.z(),0.,-v.x(),-v.y(),v.x(),0.; return m;
}
// HF returns a WORLD left-tangent Pose3 covariance [rotation, translation].
// Project at the actual antenna location, not the world origin. Inflate the
// last available optimized covariance for stale propagation and outage drift.
inline M3 predictionCov(const M6& cov, bool valid, const V3& point, double age, double gap, bool* used=nullptr) {
  Eigen::Matrix<double,3,6> H;
  H.leftCols<3>()=-skew(point); H.rightCols<3>()=M3::Identity();
  M3 P=M3::Zero();
  if(used)*used=false;
  if(valid && cov.allFinite()){
    P=H*cov*H.transpose(); P=(P+P.transpose()).eval()*0.5;
    Eigen::LLT<M3> llt(P+1e-9*M3::Identity());
    if(llt.info()!=Eigen::Success || !P.allFinite()) P.setZero();
    else if(used)*used=true;
  }
  const double dt=std::clamp(age,0.,2.);
  const double drift=std::clamp(.005*gap,0.,2.);
  V3 s(.20+.50*dt+drift,.20+.50*dt+drift,.15+.30*dt+drift);
  P.diagonal()+=s.cwiseProduct(s); return P;
}
inline double score(const V3& residual,const M3& S){
  Eigen::LLT<M3> llt(S);
  if(llt.info()!=Eigen::Success || !residual.allFinite()) return std::numeric_limits<double>::infinity();
  return residual.dot(llt.solve(residual));
}
enum class Mode{Off,Innovation,Recovery};
// Explicit compatibility profiles; do not infer a dataset from message cadence.
enum class Profile{Native10Hz,Msn1HzLegacy,I2nav1HzLegacy,Recorded2Hz,Synthetic5Hz,Standalone1Hz};
struct Limits { double gap, step, relative; int samples; double duration, ramp; };
inline Limits limits(Profile profile){
  switch(profile){
    case Profile::Native10Hz: return {.5,.25,.30,10,.9-1e-6,2.};
    case Profile::Msn1HzLegacy: return {1.5,1.5,.30,3,2.-1e-6,2.};
    case Profile::I2nav1HzLegacy: return {1.6,1.6,.75,5,3.9,5.};
    case Profile::Recorded2Hz: return {.75,.75,.30,3,1.-1e-6,2.};
    // Synthetic first: 5 samples spanning 0.8 s, no production/recorded claim.
    case Profile::Synthetic5Hz: return {.5,.35,.30,5,.8-1e-6,2.};
    case Profile::Standalone1Hz: return {2.5,2.5,.75,5,3.9,5.}; // off-only in adapter

  }
  throw std::invalid_argument("unknown GNSS quality profile");
}
inline Profile selectProfile(std::string_view name,double rate,Profile compat){
  Profile p=compat;
  if(name=="native_10hz") p=Profile::Native10Hz;
  else if(name=="msn_1hz_legacy") p=Profile::Msn1HzLegacy;
  else if(name=="i2nav_1hz_legacy" || name=="shared_1hz") p=Profile::I2nav1HzLegacy;
  else if(name=="recorded_2hz") p=Profile::Recorded2Hz;
  else if(name=="synthetic_5hz") p=Profile::Synthetic5Hz;
  else if(name=="standalone_1hz") p=Profile::Standalone1Hz;
  else if(name!="compat") throw std::invalid_argument("unknown GNSS gate profile");
  if(rate!=(p==Profile::Native10Hz?10.:p==Profile::Recorded2Hz?2.:p==Profile::Synthetic5Hz?5.:1.))
    throw std::invalid_argument("GNSS gate profile incompatible with declared rate");
  return p;
}
struct Decision{
  bool accept=false; double scale=1.,nis=0.,bridge_error=0.,bridge_limit=0.,relative_error=0.;
  const char* reason="reject"; const char* state="degraded";
};
// Exactly the original accepted-observation inflation and soft-recovery floor.
inline V3 effectiveSigma(V3 sigma,const Decision& d,double residual){
  if(d.accept){
    sigma*=d.scale;
    if(std::string_view(d.reason)=="soft_recovery") sigma=sigma.cwiseMax(V3::Constant(residual/3.));
  }
  return sigma;
}
struct Gate {
  Mode mode=Mode::Off;
  Profile profile=Profile::Native10Hz;
  double last=-1., first=-1., prev=-1., ramp_start=-1.; int n=0;
  V3 anchor_g=V3::Zero(),anchor_o=V3::Zero(),prev_g=V3::Zero(),prev_o=V3::Zero();
  bool anchor=false, trusted=false;
  static constexpr double nis_threshold=11.34486673;
  void seed(double t,const V3& g,const V3& o){last=t;anchor_g=g;anchor_o=o;anchor=true;trusted=true;}
  Decision evaluate(double t,const V3& g,const V3& predicted,const V3& odom,const M3& S){
    Decision d; const V3 residual=g-predicted;
    d.nis=score(residual,S);
    const double gap=last<0.?0.:std::max(0.,t-last);
    if(mode==Mode::Off){d.accept=true;d.reason="off";d.state="trusted";return d;}
    if(mode==Mode::Innovation){
      d.accept=std::isfinite(d.nis)&&d.nis<=nis_threshold;
      d.reason=d.accept?"innovation_pass":"innovation_reject";d.state=d.accept?"trusted":"degraded";
      if(d.accept)seed(t,g,odom);
      return d;
    }
    // A candidate can be coherent over short windows yet globally displaced.
    // Preserve the last trusted bridge across disconnection, not last raw fix.
    const auto lim=limits(profile);
    if(gap>lim.gap)trusted=false;
    const double step=prev<0.?0.:t-prev;
    d.relative_error=prev<0.?0.:std::abs((g-prev_g).norm()-(odom-prev_o).norm());
    if(prev<0. || step>lim.step || step<=0. || d.relative_error>lim.relative){first=t;n=1;}
    else ++n;
    prev=t;prev_g=g;prev_o=odom;
    if(anchor){
      const double distance=(odom-anchor_o).norm();
      d.bridge_error=std::abs((g-anchor_g).norm()-distance);
      d.bridge_limit=1.+.03*distance+.005*gap;
    }
    const bool normal=std::isfinite(d.nis)&&d.nis<=nis_threshold;
    const bool bridge_ok=!anchor||d.bridge_error<=d.bridge_limit;
    if(trusted&&normal&&d.relative_error<=lim.relative){
      d.accept=true;d.reason="innovation_pass";d.state="trusted";
      if(ramp_start>=0. && t-ramp_start<lim.ramp){d.scale=1.+2.*(1.-(t-ramp_start)/lim.ramp);d.reason="ramp";}
      seed(t,g,odom);return d;
    }
    trusted=false;
    if(!bridge_ok){first=t;n=0;d.reason="bridge_reject";d.state="degraded";return d;}
    if(n<lim.samples || t-first<lim.duration){d.reason="recovery_window";d.state="candidate";return d;}
    if(!normal){
      // Large coherent innovations are not permanently hard-rejected. Only
      // allow bounded soft recovery after independent endpoint consistency.
      if(!std::isfinite(d.nis)||!anchor){d.reason="innovation_reject";return d;}
      d.scale=std::clamp(std::sqrt(d.nis/nis_threshold),3.,30.);
      d.accept=true;d.reason="soft_recovery";d.state="candidate";
      // Do not move the trusted anchor or release Hold until normal innovations.
      return d;
    }
    d.accept=true;d.scale=3.;d.reason="recovered";d.state="trusted";ramp_start=t;seed(t,g,odom);return d;
  }
};
inline bool selfTest(){
  const M3 S=.1*M3::Identity();
  Gate a;a.mode=Mode::Innovation;a.seed(0,V3::Zero(),V3::Zero());
  if(a.evaluate(1,V3(13,0,0),V3::Zero(),V3::Zero(),S).accept) return false;
  if(!a.evaluate(2,V3(.1,0,0),V3::Zero(),V3::Zero(),S).accept)return false;
  Gate b;b.mode=Mode::Recovery;b.seed(0,V3::Zero(),V3::Zero());
  for(int i=0;i<20;++i) if(b.evaluate(100+i*.1,V3(15,0,0),V3(6,0,0),V3(6,0,0),S).accept)return false;
  if(b.trusted||b.last!=0.)return false;
  Decision d;
  for(int i=0;i<12;++i)d=b.evaluate(104+i*.1,V3(6,0,0),V3(6,0,0),V3(6,0,0),S);
  if(!d.accept||!b.trusted)return false;
  Gate c;c.mode=Mode::Recovery;c.seed(0,V3::Zero(),V3::Zero());
  for(int i=0;i<12;++i)d=c.evaluate(100+i*.1,V3(6,0,0),V3(3,0,0),V3(6,0,0),S);
  if(!d.accept||d.scale<3.||c.last!=0.||c.trusted)return false;
  Gate slow;slow.mode=Mode::Recovery;slow.profile=Profile::Msn1HzLegacy;
  slow.seed(0,V3::Zero(),V3::Zero());
  if(!slow.evaluate(1,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  if(slow.evaluate(5,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  if(slow.evaluate(6,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  if(!slow.evaluate(7,V3::Zero(),V3::Zero(),V3::Zero(),S).accept) return false;
  Gate one;one.mode=Mode::Recovery;one.profile=Profile::I2nav1HzLegacy;
  one.seed(0,V3::Zero(),V3::Zero());
  for(int i=0;i<8;++i) if(one.evaluate(10+i,V3(15,0,0),V3(6,0,0),V3(6,0,0),S).accept)return false;
  for(int i=0;i<5;++i)d=one.evaluate(20+i,V3(6,0,0),V3(6,0,0),V3(6,0,0),S);
  if(!d.accept||!one.trusted)return false;
  // Left tangent covariance consistency under shifting the coordinate origin.
  M6 P=M6::Identity(); V3 p(12,3,1),shift(100,-20,5);
  M6 A=M6::Identity();A.bottomLeftCorner<3,3>()=skew(shift);
  if((predictionCov(P,true,p,0,0)-predictionCov(A*P*A.transpose(),true,p+shift,0,0)).norm()>1e-8)return false;
  return true;
}
}
