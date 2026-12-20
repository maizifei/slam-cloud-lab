#include "gnss_quality.h"
#include "legacy_native.h"
#include "legacy_msn.h"
#include "legacy_i2nav.h"
#include <iostream>
#include <map>
#include <random>
#include <string>
#include <stdexcept>
using namespace rtk_quality;
using Counts=std::map<std::string,int>;
void require(bool b,const char* what){if(!b)throw std::runtime_error(what);}
bool same(double a,double b){return a==b || (std::isnan(a)&&std::isnan(b));}
template<class Old>
void compare(Old old,Profile profile,double period,Counts& count){
  for(int mode=0;mode<3;++mode){
    Gate fresh; fresh.mode=static_cast<Mode>(mode);fresh.profile=profile;
    Old prior=old;prior.mode=static_cast<decltype(prior.mode)>(mode);
    fresh.seed(0,V3::Zero(),V3::Zero()); prior.seed(0,V3::Zero(),V3::Zero());
    double t=0; M3 S=.1*M3::Identity(); std::mt19937 mt(82401);
    auto sample=[&](double step,const V3& g,const V3& predicted,const V3& o,const M3& cov){
      t+=step;
      auto a=prior.evaluate(t,g,predicted,o,cov);auto b=fresh.evaluate(t,g,predicted,o,cov);
      ++count[b.reason];
      require(a.accept==b.accept,"accept");
      require(std::string(a.reason)==b.reason && std::string(a.state)==b.state,"reason/state");
      require(same(a.scale,b.scale)&&same(a.nis,b.nis)&&same(a.bridge_error,b.bridge_error)&&same(a.bridge_limit,b.bridge_limit)&&same(a.relative_error,b.relative_error),"decision scalars");
      require(same(prior.last,fresh.last)&&same(prior.first,fresh.first)&&same(prior.prev,fresh.prev)&&same(prior.ramp_start,fresh.ramp_start)&&prior.n==fresh.n&&prior.anchor==fresh.anchor&&prior.trusted==fresh.trusted,"gate state");
      require(prior.anchor_g==fresh.anchor_g&&prior.anchor_o==fresh.anchor_o&&prior.prev_g==fresh.prev_g&&prior.prev_o==fresh.prev_o,"gate vectors");
      V3 sigma(.08,.09,.15);
      if(a.accept){sigma*=a.scale;if(std::string(a.reason)=="soft_recovery")sigma=sigma.cwiseMax(V3::Constant((g-predicted).norm()/3.));}
      require(sigma==effectiveSigma(V3(.08,.09,.15),b,(g-predicted).norm()),"effective sigma");
    };
    for(int i=0;i<20;++i) sample(period,V3(.1*i,0,0),V3(.1*i,0,0),V3(.1*i,0,0),S);
    sample(15,V3(18,0,0),V3(6,0,0),V3(6,0,0),S);
    for(int i=0;i<25;++i)sample(period,V3(18,0,0),V3(6,0,0),V3(6,0,0),S);
    for(int i=0;i<25;++i)sample(period,V3(6,0,0),V3(3,0,0),V3(6,0,0),S);
    for(int i=0;i<25;++i)sample(period,V3(6,0,0),V3(6,0,0),V3(6,0,0),S);
    sample(0,V3(6,0,0),V3(6,0,0),V3(6,0,0),S);
    sample(period,V3(6,0,0),V3(6,0,0),V3(6,0,0),-S);
    // Deterministic perturbations plus exact profile boundaries.
    std::uniform_real_distribution<double> noise(-1.,1.);
    const auto lim=limits(profile);
    for(double exact:{lim.gap,lim.step,lim.duration,lim.ramp})
      for(double epsilon:{-1e-7,0.,1e-7})
        sample(exact+epsilon,V3(6,0,0),V3(6,0,0),V3(6,0,0),S);
    for(int i=0;i<2000;++i){
      double x=6.+.01*i, e=noise(mt);
      sample(i%113==0?15.:period*(1.+.15*e),V3(x,e*.2,0),V3(x+(i%21==0?3.:e*.2),0,0),V3(x,0,0),S);
    }
  }
}
template<class Fn>
void covcheck(Fn legacy){
  M6 P=M6::Identity();P(0,3)=P(3,0)=.1;
  for(bool valid:{false,true})for(double age:{0.,.1,1.,8.})for(double gap:{0.,.7,25.,180.}){
    bool used0=false,used1=false;
    const V3 pos(40.,-20.,7.);
    auto a=legacy(P,valid,pos,age,gap,&used0); auto b=predictionCov(P,valid,pos,age,gap,&used1);
    require(used0==used1 && a==b,"prediction covariance");
    M6 invalid=-P;
    a=legacy(invalid,valid,pos,age,gap,&used0); b=predictionCov(invalid,valid,pos,age,gap,&used1);
    require(used0==used1 && a==b,"invalid prediction covariance");
  }
}
int main(){
  require(selfTest()&&legacy_native::selfTest()&&legacy_msn::selfTest()&&legacy_i2nav::selfTest(),"original or common selfTest");
  Counts native,msn,i2;
  legacy_native::Gate a;
  legacy_msn::Gate b; b.max_gap=1.5;b.max_step=1.5;b.recovery_samples=3;b.recovery_window=2.;
  legacy_i2nav::Gate c;c.nominal_period=1.;
  compare(a,Profile::Native10Hz,.1,native);
  compare(b,Profile::Msn1HzLegacy,1.,msn);
  compare(c,Profile::I2nav1HzLegacy,1.,i2);
  // Both generated headers also retain their original native 10 Hz branch.
  Counts native_msn,native_i2;
  compare(legacy_msn::Gate{},Profile::Native10Hz,.1,native_msn);
  compare(legacy_i2nav::Gate{},Profile::Native10Hz,.1,native_i2);
  require(native==native_msn&&native==native_i2,"generated 10 Hz branches");
  covcheck(legacy_native::predictionCov);covcheck(legacy_msn::predictionCov);covcheck(legacy_i2nav::predictionCov);
  require(selectProfile("compat",10.,Profile::Native10Hz)==Profile::Native10Hz,"native compat");
  require(selectProfile("compat",1.,Profile::Msn1HzLegacy)==Profile::Msn1HzLegacy,"msn compat");
  require(selectProfile("compat",1.,Profile::I2nav1HzLegacy)==Profile::I2nav1HzLegacy,"i2nav compat");
  require(selectProfile("shared_1hz",1.,Profile::Msn1HzLegacy)==Profile::I2nav1HzLegacy,"opt in");
  for(auto name:{"bad","shared_1hz","msn_1hz_legacy","i2nav_1hz_legacy"}) {
    bool rejected=false;try{selectProfile(name,10.,Profile::Native10Hz);}catch(const std::invalid_argument&){rejected=true;}
    require(rejected,"invalid profile/rate");
  }
  for(auto* counts:{&native,&msn,&i2}){
    for(auto reason:{"off","innovation_pass","innovation_reject","bridge_reject","recovery_window","soft_recovery","recovered","ramp"})
      require(counts->count(reason)>0,"required reason not exercised");
    int total=0;for(auto [key,value]:*counts){std::cout<<key<<"="<<value<<" ";total+=value;}
    std::cout<<"total="<<total<<"\n";
  }
  std::cout<<"PASS: all 5 legacy profile/rate comparisons, full state, covariance and sigma\n";
}
