// Synthetic HF API/factor fixture. NOT a dataset accuracy test or runtime adapter.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <gtsam/geometry/Pose3.h>
#include "holistic_fusion/config/StaticTransforms.h"
#include "holistic_fusion/interface/HolisticFusionClassic.h"
#include "holistic_fusion/interface/HolisticFusionHolistic.h"

using Pose=Eigen::Isometry3d;
using V6=Eigen::Matrix<double,6,1>;
using namespace holistic_fusion;
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
class Frames final: public StaticTransforms {
 public:
  Frames(){setImuFrame("imu");setInitializationFrame("imu");setBaseLinkFrame("imu");
    setWorldFrame("prior_map");setOdomFrame("hf_odom");}
  bool findTransformations() override{return true;}
};
class Fixture final: public HolisticFusionClassic,public HolisticFusionHolistic {};
using Obs=UnaryMeasurementXDAbsolute<Pose,6>;
Obs obs(const std::string& name,double t,const Pose& T,const std::string& frame,const V6& sigma){
  // HF consumes SIGMAS, GTSAM tangent order [rotation, translation].
  const V6 align=V6::Constant(.1),walk=V6::Constant(.01);
  return Obs(name,10,"imu","imu_corrected",RobustNorm::None(),t,10.,T,sigma,frame,"prior_map",align,walk);
}
int main(int argc,char** argv){
 try{
  check(argc==2,"pass map_off or map_on");
  std::string arm(argv[1]);check(arm=="map_off"||arm=="map_on","unknown arm");
  const bool on=arm=="map_on";
  auto cfg=std::make_shared<GraphConfig>();
  cfg->imuRate_=200.;cfg->createStateEveryNthImuMeasurement_=5;cfg->imuBufferLength_=800;
  cfg->useImuSignalLowPassFilter_=false;cfg->estimateGravityFromImuFlag_=false;
  cfg->gravityMagnitude_=9.806;cfg->realTimeSmootherLag_=2.;
  cfg->realTimeSmootherUseCholeskyFactorizationFlag_=false;
  cfg->centerMeasurementsAtKeyframePositionBeforeAlignmentFlag_=true;
  cfg->optimizeReferenceFramePosesWrtWorldFlag_=true;
  cfg->optimizeExtrinsicSensorToSensorCorrectedOffsetFlag_=false;
  cfg->minOptimizationFrequency_=1.;cfg->maxOptimizationFrequency_=10.;
  cfg->accNoiseDensity_=.03;cfg->gyroNoiseDensity_=.003;
  cfg->accBiasRandomWalkNoiseDensity_=.001;cfg->gyroBiasRandomWalkNoiseDensity_=.0001;
  Fixture f;f.setup(cfg,std::make_shared<Frames>());
  Pose T_M_O=Pose::Identity();T_M_O.linear()=Eigen::AngleAxisd(.73,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_M_O.translation()=Eigen::Vector3d(3.,-2.,.4);
  const Pose T_O_I=Pose::Identity();
  const double pi=std::acos(-1.);
  const V6 map_sigma=(V6()<<10*pi/180,10*pi/180,10*pi/180,.5,.5,.5).finished();
  const V6 lio_sigma=(V6()<<.03,.03,.03,.1,.1,.15).finished();
  // With isotropic blocks, map-axis rotation to body-local tangent leaves each block unchanged.
  auto seed=obs("MapInit",1.,T_M_O*T_O_I,"prior_map",map_sigma);
  check(!f.initHeadingAndPosition(seed),"accepted init before gravity");
  std::shared_ptr<SafeIntegratedNavState> st;
  std::shared_ptr<SafeNavStateWithCovarianceAndBias> opt;
  V6 received;int ticks=0;
  auto imu=[&](){
    const double t=1.+(++ticks)*.005;
    f.addCoreImuMeasurementAndGetState(Eigen::Vector3d(0,0,cfg->gravityMagnitude_),Eigen::Vector3d::Zero(),t,st,opt,received);
    return t;
  };
  for(int i=0;i<800&&!f.areRollAndPitchInited();++i)imu();
  check(f.areRollAndPitchInited(),"gravity not aligned");
  double now=1.+ticks*.005;
  // Identical causal seed in both arms, not a map factor. Separate local frame.
  check(f.initWorldFrameToFixedFrameTransform(T_M_O,"lio_world"),"LIO registration failed");
  const auto approved_seed=obs("MapInit",now,T_M_O*T_O_I,"prior_map",map_sigma);
  check(f.initHeadingAndPosition(approved_seed),"native map heading/position init failed");
  check(!f.initHeadingAndPosition(approved_seed),"second initialization accepted");
  f.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",now,T_O_I,"lio_world",lio_sigma)); // marks valid first measurement only
  imu();check(f.isGraphInited()&&st,"graph not initialized");
  check((st->getT_W_Ik().matrix()-T_M_O.matrix()).norm()<1e-5,"world pose does not match map seed");
  std::cout<<std::setprecision(17)<<"C0B_INIT,"<<arm<<","<<st->getT_W_Ik().translation().transpose()<<"\n";
  double last_map=0.;int submitted=0;
  // Identical LIO+IMU tape. Delay observations by 50ms in sensor time.
  // Map-on adds 5 distinct fixed-world observations; none at startup.
  for(int j=0;j<400;++j){
    now=imu();
    if(j>=30 && j%20==10){
      const double t=now-.05;
      f.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",t,T_O_I,"lio_world",lio_sigma));
      if(on && submitted<5 && j>=90){
        Pose m=T_M_O;m.translation().x()+=.2; // distinct synthetic candidate
        f.addUnaryPose3AbsoluteMeasurement(obs("MapAbsolute",t,m,"prior_map",map_sigma));
        ++submitted;last_map=t;
      }
    }
    // Allow the native asynchronous optimizer to execute.
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if(on){
    // Direct negative association checks bypass adapter intentionally; never insert a future/stale factor.
    f.addUnaryPose3AbsoluteMeasurement(obs("MapAbsolute",now+1.,T_M_O,"prior_map",map_sigma));
    f.addUnaryPose3AbsoluteMeasurement(obs("MapAbsolute",.1,T_M_O,"prior_map",map_sigma));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  now=imu();
  check(opt!=nullptr,"no actual optimized HF state");
  check(opt->getTimeK()>last_map && opt->getT_W_Ik().matrix().allFinite() && opt->getPoseCovariance().allFinite(),"invalid optimized state");
  check((opt->getT_W_Ik().translation()-T_M_O.translation()).norm()<1.,"synthetic state divergence");
  std::cout<<std::setprecision(17)<<"C0B_RESULT,"<<arm<<","<<submitted<<","<<last_map<<","<<opt->getTimeK()<<","<<opt->getT_W_Ik().translation().x()<<","<<opt->getT_W_Ik().translation().y()<<","<<opt->getT_W_Ik().translation().z()<<std::endl;
  return 0;
 }catch(const std::exception& e){std::cerr<<"C0B_ERROR "<<e.what()<<std::endl;return 1;}
}
