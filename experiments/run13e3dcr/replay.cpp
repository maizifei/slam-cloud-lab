#include "holistic_fusion/core/GraphManager.h"
#include "holistic_fusion/interface/HolisticFusionClassic.h"
#include <cmath>
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>
#include <string>
#include <algorithm>
#include <limits>
#include "policy.hpp"
using namespace holistic_fusion;
using namespace gtsam;
constexpr double pi=3.14159265358979323846;
double wrap(double x){return std::remainder(x,2*pi);}
void check(bool v,const char* msg){if(!v)throw std::runtime_error(msg);}
struct Imu{double t,bag;Vector3 a,w;};
struct Event{double t,topArrival,botArrival,topYaw,botYaw,topSigma,botSigma;bool topQuality,botQuality,topGuard,botGuard,holdout;};
std::vector<std::vector<double>> readCsv(const std::string& path,size_t n){
  std::ifstream f(path);check(bool(f),"open CSV");std::string line,cell;std::getline(f,line);
  std::vector<std::vector<double>> rows;
  while(std::getline(f,line)){if(line.empty())continue;std::istringstream row(line);std::vector<double> v;
    while(std::getline(row,cell,',')){double x=std::stod(cell);check(std::isfinite(x),"nonfinite CSV value");v.push_back(x);}
    check(v.size()==n,"CSV column count");rows.push_back(v);}
  check(!rows.empty(),"empty CSV");return rows;
}
UnaryMeasurementXDAbsolute<double,1> measurement(double t,double yaw,double sigma,double effectiveSigmaLimit){
  Eigen::Matrix<double,1,1> s;s<<sigma;
  // Deliberately only a relative yaw diagnostic frame. No claimed antenna vector.
  return {"GNSS_heading",1,"heading_baseline","heading_baseline",RobustNorm::Huber(3.),t,effectiveSigmaLimit,yaw,s,"world","world",std::nullopt};
}
void replay(const std::string& mode,const std::vector<Imu>& imu,const std::vector<Event>& events,std::ofstream& trace,std::ofstream& receipts,std::ofstream& states,std::ofstream& gates,double bottomAnchorOffset){
  auto cfg=std::make_shared<GraphConfig>();
  cfg->imuRate_=125;cfg->createStateEveryNthImuMeasurement_=2;
  cfg->realTimeSmootherLag_=2.;cfg->useImuSignalLowPassFilter_=false;
  cfg->realTimeSmootherUseCholeskyFactorizationFlag_=false;
  const bool online=mode.find("_online")!=std::string::npos;
  const bool tight=mode.find("tight")!=std::string::npos;
  const bool relative=mode=="bottom_relative"||mode=="bottom_relative_tight";
  const bool confirm=mode=="bottom_confirm3";
  const bool ramp=mode.find("_ramp")!=std::string::npos;
  const int onlineConfirm=mode.find("online3")!=std::string::npos?3:2;
  dc::Gate gate(onlineConfirm,ramp);
  if(tight)cfg->initialGyroBiasStdDev_=0.001; // diagnostic only; original 0.1 rad/s
  std::cout<<"DC CONFIG "<<mode<<" gyro_prior_sigma="<<cfg->initialGyroBiasStdDev_
           <<" gyro_rw="<<cfg->gyroBiasRandomWalkNoiseDensity_<<" use_bias="<<cfg->usingBiasForPreIntegrationFlag_
           <<" relative_anchor="<<relative<<" confirm3="<<confirm<<"\n";
  auto manager=std::make_unique<GraphManager>(cfg,"imu","world");
  auto buffer=std::make_shared<ImuBuffer>(cfg);
  SafeIntegratedNavState state;
  std::shared_ptr<SafeNavStateWithCovarianceAndBias> optimized;
  size_t first=0;while(first<imu.size()&&imu[first].t<1.)++first;
  check(first>0&&first+1<imu.size(),"IMU anchor bracket");
  check(manager->initImuIntegrators(cfg->gravityMagnitude_),"init integrators");
  // Level, zero-position/velocity and yaw=0 relative gauge: intentionally not real global initialization.
  check(manager->initPoseVelocityBiasGraph(imu[first].t,Pose3(),Pose3(),cfg->gyroBiasPrior_),"graph init");
  buffer->addToImuBuffer(imu[first-1].t,imu[first-1].a,imu[first-1].w);
  buffer->addToImuBuffer(imu[first].t,imu[first].a,imu[first].w);
  size_t e=0,h=0;int accepted=0,requested=0,guardRejected=0,held=0;
  bool isTop=mode.rfind("top_",0)==0,isOff=mode=="off",isBottomGuard=!isTop&&!isOff&&mode!="bottom_fixed_only";
  int confirmStreak=0,confirmWait=0;
  // An independent nominal SO(3) rotation stream, propagated only from received raw IMU.
  // Initial relative gauge is identity; do not use a GNSS update or optimized bias in this predictor.
  Rot3 predictor;
  size_t nextPrediction=0;
  std::vector<double> predicted(events.size(),std::numeric_limits<double>::quiet_NaN());
  auto logState=[&](){
    const auto& g=manager->getOptimizedGraphState();
    const auto rp=g.navState().pose().rotation().rpy();
    const auto w=g.imuBias().gyroscope(),a=g.imuBias().accelerometer();
    check(rp.allFinite()&&w.allFinite()&&a.allFinite(),"nonfinite graph bias or rotation");
    states<<mode<<','<<g.ts()<<','<<rp(0)<<','<<rp(1)<<','<<rp(2)<<','
          <<w(0)<<','<<w(1)<<','<<w(2)<<','<<a(0)<<','<<a(1)<<','<<a(2)<<'\n';
  };
  logState();
  for(size_t i=first+1;i<imu.size();i++){
    const auto& sample=imu[i];check(sample.t>imu[i-1].t,"IMU order");
    if(online){
      double cursor=imu[i-1].t;
      // Piecewise constant midpoint angular rate over one received IMU interval.
      Vector3 mid=(imu[i-1].w+sample.w)*.5;
      while(nextPrediction<events.size()&&events[nextPrediction].t<=sample.t){
        const double et=events[nextPrediction].t;
        check(et>=cursor,"event before IMU predictor bracket");
        predictor=predictor.compose(Rot3::Expmap(mid*(et-cursor)));
        cursor=et;predicted[nextPrediction++]=predictor.yaw();
      }
      predictor=predictor.compose(Rot3::Expmap(mid*(sample.t-cursor)));
    }
    buffer->addToImuBuffer(sample.t,sample.a,sample.w);
    bool key=((i-first)%2==0);
    manager->addImuFactorAndGetState(state,optimized,buffer,sample.t,key);
    if(!key)continue;
    bool needUpdate=(i-first)%20==0;
    while(e<events.size()){
      const auto& z=events[e];
      double arrival=isTop?z.topArrival:z.botArrival;
      if(sample.t<std::max(z.t+.08,arrival)||sample.bag<arrival) break;
      if(z.holdout){++e;continue;}
      bool enabled=!isOff&&(isTop?z.topGuard:(isBottomGuard?z.botGuard:z.botQuality));
      double yaw=isTop?z.topYaw:z.botYaw,sigma=isTop?z.topSigma:z.botSigma;
      if(relative || (online&&!isTop))yaw=wrap(yaw-bottomAnchorOffset);
      if(online){
        check(e<nextPrediction&&std::isfinite(predicted[e]),"future or missing rotation predictor");
        auto decision=gate.step(z.t,isTop?z.topQuality:z.botQuality,yaw,predicted[e],sigma);
        const double effectiveLimit=dc::factorSigmaLimit(ramp);
        if(decision.use)check(dc::validBaseSigma(sigma)&&decision.sigma>0.&&decision.sigma<=effectiveLimit,"invalid policy sigma contract");
        gates<<mode<<','<<z.t<<','<<sample.t<<','<<yaw<<','<<predicted[e]<<','<<decision.innovation<<','
             <<(isTop?z.topQuality:z.botQuality)<<','<<decision.status<<','<<decision.streak<<','
             <<decision.accepted_in_track<<','<<sigma<<','<<decision.sigma<<','<<dc::maxBaseSigma<<','<<effectiveLimit<<'\n';
        if(!decision.use){
          receipts<<mode<<','<<z.t<<','<<sample.t<<','<<decision.status<<",0,0\n";
          ++e;continue;
        }
        enabled=true;sigma=decision.sigma;
      }
      if(confirm){
        if(!enabled)confirmStreak=0;
        else if(++confirmStreak<3){
          ++confirmWait;
          receipts<<mode<<','<<z.t<<','<<sample.t<<",confirmation_wait,0,0\n";
          ++e;continue;
        }
      }
      if(enabled){
        ++requested;
        bool ok=manager->addAuditedGnssYawFactor(measurement(z.t,yaw,sigma,dc::factorSigmaLimit(online&&ramp)),Rot3());
        accepted+=ok;needUpdate=true;
        receipts<<mode<<','<<z.t<<','<<sample.t<<','<<(ok?"buffered":"api_rejected")<<','<<yaw<<','<<sigma<<'\n';
        if(!ok){
          receipts.flush();gates.flush();states.flush();trace.flush();
          std::cerr<<"D-C-R API REJECT "<<mode<<" epoch="<<z.t<<" sigma="<<sigma
                   <<" effective_ceiling="<<dc::factorSigmaLimit(online&&ramp)<<"\n";
          throw std::runtime_error("audited yaw factor request rejected");
        }
      }else{
        if(!isOff)++guardRejected;
        receipts<<mode<<','<<z.t<<','<<sample.t<<','<<(isOff?"disabled":"quality_or_innovation_rejected")<<",0,0\n";
      }
      ++e;
    }
    while(h<events.size()&&!events[h].holdout)++h;
    bool eval=h<events.size()&&sample.t>=events[h].t;
    if(eval||needUpdate){
      manager->updateGraph();
      const auto& g=manager->getOptimizedGraphState();
      check(g.navState().pose().matrix().allFinite(),"nonfinite posterior");
      check(std::abs(g.ts()-sample.t)<1e-5,"optimizer state timestamp mismatch");
      logState();
      if(eval){
        const auto& z=events[h];double delta=g.ts()-z.t;
        if(delta>=0&&delta<=.025){
          trace<<mode<<','<<z.t<<','<<g.ts()<<','<<g.navState().pose().rotation().yaw()<<','<<z.topYaw<<','<<z.botYaw<<'\n';
          ++held;
        }
        ++h;
      }
    }
  }
  check(e==events.size(),"not all events consumed");check(held>=6,"insufficient held-out graph observations");
  if(!isOff)check(requested>0&&accepted==requested,"insufficient graph association acceptance");
  if(isOff)check(accepted==0,"off buffered heading");
  std::cout<<"D-C-R CASE "<<mode<<" requested="<<requested<<" buffered="<<accepted<<" guarded_rejected="<<guardRejected<<" confirmation_wait="<<confirmWait<<" heldout="<<held<<"\n";
}
int main(int argc,char** argv){
  try{
    check(argc==7,"usage: replay INPUT_DIR trace.csv receipts.csv states.csv anchor_offset_file gates.csv");
    double bottomAnchorOffset=0.;
    std::ifstream anchor(argv[5]);check(bool(anchor>>bottomAnchorOffset)&&std::isfinite(bottomAnchorOffset)&&std::abs(bottomAnchorOffset)<.2,"invalid derived anchor offset");
    std::vector<Imu> imu;std::vector<Event> events;
    for(auto& x:readCsv(std::string(argv[1])+"/imu.csv",8))imu.push_back({x[0],x[1],Vector3(x[2],x[3],x[4]),Vector3(x[5],x[6],x[7])});
    for(auto& x:readCsv(std::string(argv[1])+"/events.csv",12))events.push_back({x[0],x[1],x[2],x[3],x[4],x[5],x[6],bool(x[7]),bool(x[8]),bool(x[9]),bool(x[10]),bool(x[11])});
    std::ofstream trace(argv[2]),receipts(argv[3]),states(argv[4]);check(bool(trace)&&bool(receipts)&&bool(states),"open evidence outputs");
    trace<<std::setprecision(17)<<"case,epoch_s,key_s,posterior_yaw_rad,top_proxy_rad,bottom_proxy_rad\n";
    receipts<<std::setprecision(17)<<"case,epoch_s,release_key_s,status,yaw_rad,sigma_rad\n";
    states<<std::setprecision(17)<<"case,key_s,roll_rad,pitch_rad,yaw_rad,bgx_rad_s,bgy_rad_s,bgz_rad_s,bax_m_s2,bay_m_s2,baz_m_s2\n";
    std::ofstream gates(argv[6]);check(bool(gates),"open causal decisions");
    gates<<std::setprecision(17)<<"case,epoch_s,release_key_s,yaw_rad,predicted_rad,innovation_rad,quality,status,streak,accepted_in_track,base_sigma_rad,used_sigma_rad,base_sigma_cap_rad,effective_sigma_cap_rad\n";
    for(const auto& mode:{"off","top_guard","bottom_guard","bottom_relative_tight","top_tight",
        "bottom_online2","bottom_online2_ramp","bottom_online3","bottom_online3_ramp",
        "bottom_online2_ramp_tight","top_online2_ramp","top_online3_ramp","top_online2_ramp_tight"}){
      replay(mode,imu,events,trace,receipts,states,gates,bottomAnchorOffset);trace.flush();receipts.flush();states.flush();gates.flush();
    }
    return 0;
  }catch(const std::exception& e){std::cerr<<"D-C-R FAIL: "<<e.what()<<'\n';return 1;}
}
