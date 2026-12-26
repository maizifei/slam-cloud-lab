#include "compatibility_profile.h"
#include "fix_admission.h"
#include "motion_heading.h"
#include <cassert>
#include <iostream>
#include <limits>
using rtk_quality::Gate;using rtk_quality::Mode;using rtk_quality::M3;
void recovery(const unified_fusion::CompatibilityProfile& p){
  Gate g;g.mode=Mode::Recovery;g.profile=p.quality;
  const V3 zero=V3::Zero(),moved(6,0,0);M3 S=.1*M3::Identity();
  g.seed(100.,zero,zero);
  double dt=1./p.rate_hz;
  // 20 s outage, repeat false fixes incompatible with the trusted bridge.
  for(int i=0;i<15;++i)assert(!g.evaluate(120.+i*dt,V3(30,0,0),moved,moved,S).accept);
  assert(!g.trusted&&g.last==100.);
  auto lim=rtk_quality::limits(p.quality);
  for(int i=0;i<lim.samples-1;++i)assert(!g.evaluate(140.+i*dt,moved,moved,moved,S).accept);
  auto d=g.evaluate(140.+(lim.samples-1)*dt,moved,moved,moved,S);
  assert(d.accept&&g.trusted&&std::string_view(d.reason)=="recovered"&&d.scale==3.);
  assert(g.evaluate(140.+lim.samples*dt,moved,moved,moved,S).accept);
  std::cout<<p.name<<" recovery: false fix rejected; required window recovered; duration="<<(lim.samples-1)*dt<<"s\n";
}
int main(){
  auto p2=unified_fusion::select("recorded_2hz",2.),p5=unified_fusion::select("synthetic_5hz",5.),sp=unified_fusion::select("standalone_1hz",1.);
  assert(p2.continuity_s==.75&&p2.quality==rtk_quality::Profile::Recorded2Hz&&p2.factor_label=="GNSS_fixed");
  assert(p5.quality==rtk_quality::Profile::Synthetic5Hz&&sp.factor_label=="GNSS_standalone");
  recovery(p2);recovery(p5);
  // 10 Hz deterministic source tape, decimate without adding/interpolating epochs.
  for(auto p:{p2,p5}){
    int stride=static_cast<int>(10./p.rate_hz);Gate g;g.mode=Mode::Recovery;g.profile=p.quality;g.seed(10.,V3::Zero(),V3::Zero());
    int n=0;for(int i=stride;i<=100;i+=stride){double t=10.+i*.1;V3 x(i*.01,0,0);assert(g.evaluate(t,x,x,x,.1*M3::Identity()).accept);++n;}
    assert(n==static_cast<int>(10*p.rate_hz));std::cout<<p.name<<" 10Hz-decimated native tape epochs="<<n<<"\n";
  }
  using A=unified_fusion::FixAdmission;
  M3 C=100.*M3::Identity();assert(unified_fusion::standaloneFix(0,30,100,10,true,C)==A::Accept);
  assert(unified_fusion::standaloneFix(-1,30,100,10,true,C)!=A::Accept);
  assert(unified_fusion::standaloneFix(0,30,100,10,false,C)!=A::Accept);
  C(0,1)=2.;assert(unified_fusion::standaloneFix(0,30,100,10,true,C)!=A::Accept);
  C(0,1)=0.;C(1,1)=-1.;assert(unified_fusion::standaloneFix(0,30,100,10,true,C)!=A::Accept);
  C(1,1)=std::numeric_limits<double>::quiet_NaN();assert(unified_fusion::standaloneFix(0,30,100,10,true,C)!=A::Accept);
  const Eigen::Matrix3d R=Eigen::AngleAxisd(.6,V3::UnitZ()).toRotationMatrix();const V3 shift(4,7,2),lever(-1.5,.3,.2);
  std::deque<Pair> clean,weak,stationary,outlier;
  for(int i=0;i<40;++i){
    V3 x(i*2.,std::sin(i*.2)*4,0.);const Eigen::Matrix3d q=Eigen::AngleAxisd(.04*i,V3::UnitZ()).toRotationMatrix();
    V3 antenna=x+q*lever;V3 enu=R*antenna+shift;
    clean.push_back({double(i),antenna,enu,1.});weak.push_back({double(i),x*.01,R*(x*.01)+shift,100.});stationary.push_back({double(i),V3::Zero(),enu,1.});
    double v=i%5==0?400.:1.;V3 z=enu;if(i%5==0)z+=V3(20,-35,0);outlier.push_back({double(i),antenna,z,v});
  }
  auto f=weightedFit(clean,0,clean.size());assert(f.valid&&std::abs(f.yaw-.6)<1e-12&&(f.trans-shift).norm()<1e-10);
  assert(weightedFit(clean,0,20).valid&&weightedFit(clean,20,40).valid);
  assert(!weightedFit(weak,0,weak.size()).valid&&!weightedFit(stationary,0,stationary.size()).valid);
  auto w=weightedFit(outlier,0,outlier.size()),u=fit(outlier,0,outlier.size());assert(w.valid&&std::abs(w.yaw-.6)<std::abs(u.yaw-.6));
  bool rejected=false;try{unified_fusion::select("synthetic_5hz",2.);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  std::cout<<"standalone weighting: known lever once, static/weak rejected, high-variance outliers downweighted; covariance invalid rejected\n";
  std::cout<<"P2-D1 synthetic policy gates PASS (not recorded 5 Hz or absolute accuracy)\n";
}
