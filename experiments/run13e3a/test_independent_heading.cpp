#include "HeadingObservation.h"
#include "holistic_fusion/core/GraphManager.h"
#include "holistic_fusion/factors/non_expression/unaryYawFactor.h"
#include "holistic_fusion/interface/HolisticFusionClassic.h"
#include <gtsam/base/numericalDerivative.h>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <functional>
#include <optional>
#include <string>
using namespace holistic_fusion;
using namespace gtsam;
void require(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
void near(double a,double b,double t,const char* what){require(std::abs(a-b)<t,what);}
double compass(double y){
  double a=90.-y*180./e3::pi;
  a=std::fmod(a,360.);
  return a<0.?a+360.:a;
}
void geometric_contract(){
  // Tilted IMU mount and nonhorizontal ordered baseline; use full baseline rotation.
  const e3::Config cfg{{.46, .11, .20},.025,.05,5.};
  const auto H=e3::headingFrame(cfg.baseline_I);
  require(H.col(0).isApprox(cfg.baseline_I.normalized(),1e-12),"baseline frame x");
  require((H.transpose()*H).isApprox(Eigen::Matrix3d::Identity(),1e-12),"baseline frame orthogonality");
  near(H.determinant(),1.,1e-12,"baseline frame handedness");
  const Rot3 R_W_I=Rot3::RzRyRx(.21,-.43,2.92);
  const double yaw_E_W=.53;
  const Rot3 R_I_H(H);
  const double yaw_E_H=(Rot3::Rz(yaw_E_W)*R_W_I*R_I_H).yaw();
  const e3::Input raw{100.,compass(yaw_E_H),.75,cfg.baseline_I.norm(),true};
  auto obs=e3::convert(cfg,raw,yaw_E_W);
  require(bool(obs),"valid independent heading rejected");
  near(e3::wrap(obs->yaw_W_H_rad-(R_W_I*R_I_H).yaw()),0.,1e-12,"ENU/world conversion");
  near(obs->sigma_rad,e3::rad(.75),1e-12,"stddev unit");
  const Pose3 T(R_W_I,Point3(13,4,1));
  const auto noise=noiseModel::Isotropic::Sigma(1,obs->sigma_rad);
  const YawFactor f(0,obs->yaw_W_H_rad,noise,R_I_H);
  Matrix M;
  require(f.evaluateError(T,M).norm()<1e-10 && M.rightCols(3).norm()==0.,"native yaw factor residual/translation Jacobian");
  const std::function<Vector1(const Pose3&)> fun=[&](const Pose3& a){return Vector1(f.evaluateError(a));};
  require(M.isApprox(numericalDerivative11<Vector1,Pose3>(fun,T),1e-5),"native yaw Jacobian");
  auto reverse=cfg;reverse.baseline_I=-cfg.baseline_I;
  auto reverse_raw=raw;reverse_raw.azimuth_deg=compass(e3::wrap(yaw_E_H+e3::pi));
  const auto other=e3::convert(reverse,reverse_raw,yaw_E_W);
  require(other.has_value(),"reverse ordered heading");
  const YawFactor reversed(0,other->yaw_W_H_rad,noise,Rot3(other->R_I_H));
  require(reversed.evaluateError(T).norm()<1e-10,"reversing baseline and azimuth did not agree");
  const YawFactor wrong(0,other->yaw_W_H_rad,noise,R_I_H);
  near(std::abs(wrong.evaluateError(T)(0)),e3::pi,1e-10,"unmatched antenna order not observable");
  const YawFactor wrapped(0,-e3::pi+.01,noise);
  near(wrapped.evaluateError(Pose3(Rot3::Rz(e3::pi-.01),Point3()))(0),-.02,1e-10,"angle wrapping");
  require(!e3::convert(cfg,raw,std::nullopt),"heading before world alignment");
  auto bad=raw;bad.fixed_valid=false;require(!e3::convert(cfg,bad,yaw_E_W),"invalid quality");
  bad=raw;bad.baseline_length_m+=.1;require(!e3::convert(cfg,bad,yaw_E_W),"invalid baseline length");
  bad=raw;bad.sigma_deg=0.;require(!e3::convert(cfg,bad,yaw_E_W),"zero sigma");
  bad=raw;bad.sigma_deg=6.;require(!e3::convert(cfg,bad,yaw_E_W),"excess sigma");
  bad=raw;bad.azimuth_deg=360.;require(!e3::convert(cfg,bad,yaw_E_W),"invalid angle");
  bad=raw;bad.azimuth_deg=std::numeric_limits<double>::quiet_NaN();require(!e3::convert(cfg,bad,yaw_E_W),"nan angle");
  bad=raw;bad.timestamp_s=0.;require(!e3::convert(cfg,bad,yaw_E_W),"invalid time");
  bad=raw;bad.sigma_deg=.001;const auto floor=e3::convert(cfg,bad,yaw_E_W);
  require(bool(floor),"sigma floor rejected");
  near(floor->sigma_rad,e3::rad(cfg.sigma_floor_deg),1e-12,"sigma floor");
  std::cout<<"E3 geometry/quality contract PASS\n";
}
UnaryMeasurementXDAbsolute<double,1> measurement(double t,double yaw,
 double sigma=.02,const std::string& frame="world",const std::string& name="GNSS_heading",bool robust=true) {
  Eigen::Matrix<double,1,1> s;s<<sigma;
  // HF's native constructor requires alignment noise when fixed != world.
  // Supply it ONLY for the intentionally wrong-frame graph-negative fixture,
  // so it reaches addAuditedGnssYawFactor rather than throwing at construction.
  std::optional<Eigen::Matrix<double,6,1>> alignment;
  if(frame!="world") alignment=Eigen::Matrix<double,6,1>::Ones().eval();
  return {name,10,"heading_baseline","heading_baseline",robust?RobustNorm::Huber(3.):RobustNorm::None(),
          t,.1,yaw,s,frame,"world",alignment};
}
struct Replay {
  std::shared_ptr<GraphConfig> cfg=std::make_shared<GraphConfig>();
  std::unique_ptr<GraphManager> manager;
  std::shared_ptr<ImuBuffer> buffer;
  SafeIntegratedNavState state;
  std::shared_ptr<SafeNavStateWithCovarianceAndBias> optimized;
  explicit Replay(int n=20){
    cfg->imuRate_=100;cfg->createStateEveryNthImuMeasurement_=2;
    cfg->realTimeSmootherLag_=2.;cfg->useImuSignalLowPassFilter_=false;
    cfg->realTimeSmootherUseCholeskyFactorizationFlag_=false;
    manager=std::make_unique<GraphManager>(cfg,"imu","world");
    require(!manager->addAuditedGnssYawFactor(measurement(1.,.1),Rot3()),"uninitialized graph accepted");
    require(manager->initImuIntegrators(cfg->gravityMagnitude_),"IMU init");
    require(manager->initPoseVelocityBiasGraph(1.,Pose3(),Pose3(),cfg->gyroBiasPrior_),"graph init");
    buffer=std::make_shared<ImuBuffer>(cfg);
    const Eigen::Vector3d acc(0.,0.,cfg->gravityMagnitude_);
    buffer->addToImuBuffer(.99,acc,Vector3::Zero());
    buffer->addToImuBuffer(1.,acc,Vector3::Zero());
    for(int i=1;i<=n;i++){
      const double t=1.+.01*i;
      buffer->addToImuBuffer(t,acc,Vector3::Zero());
      manager->addImuFactorAndGetState(state,optimized,buffer,t,i%2==0);
    }
  }
  double updateYaw(){
    manager->updateGraph();
    const auto& s=manager->getOptimizedGraphState();
    require(s.navState().pose().matrix().allFinite(),"nonfinite optimized pose");
    return s.navState().pose().rotation().yaw();
  }
};
void graph_contract(){
  constexpr double target=.10;
  Replay control;
  const double base=control.updateYaw();
  Replay active;
  auto& g=*active.manager;
  require(!g.addAuditedGnssYawFactor(measurement(1.21,target),Rot3()),"future accepted");
  require(!g.addAuditedGnssYawFactor(measurement(.94,target),Rot3()),"out-of-gate accepted");
  require(!g.addAuditedGnssYawFactor(measurement(1.151,target,0.),Rot3()),"zero sigma accepted");
  require(!g.addAuditedGnssYawFactor(measurement(1.151,target,.2),Rot3()),"excess sigma accepted");
  // E3-A (run 50219963696) failed at construction, before graph validation.
  // Verify both guards independently: HF construction without alignment
  // must reject map/world; a constructible map-relative observation must
  // still be rejected by the dedicated world-yaw graph API.
  bool constructorRejected=false;
  try {
    Eigen::Matrix<double,1,1> s;s<<.02;
    const UnaryMeasurementXDAbsolute<double,1> wrong(
        "GNSS_heading",10,"heading_baseline","heading_baseline",RobustNorm::Huber(3.),
        1.151,.1,target,s,"map","world");
    (void)wrong;
  } catch (const std::runtime_error& e) {
    constructorRejected=std::string(e.what()).find("fixed frame has to be the world frame")!=std::string::npos;
  }
  require(constructorRejected,"native wrong-frame constructor guard not verified");
  std::cout<<"E3 native wrong-frame constructor guard PASS\n";
  const auto wrongFrame=measurement(1.151,target,.02,"map");
  require(wrongFrame.fixedFrameName()=="map" && wrongFrame.worldFrameName()=="world" &&
          wrongFrame.initialSe3AlignmentNoise().norm()>0.,"wrong-frame graph fixture malformed");
  require(!g.addAuditedGnssYawFactor(wrongFrame,Rot3()),"wrong frame accepted");
  require(!g.addAuditedGnssYawFactor(measurement(1.151,target,.02,"world","course_over_ground"),Rot3()),"wrong measurement name accepted");
  require(!g.addAuditedGnssYawFactor(measurement(1.151,target,.02,"world","GNSS_heading",false),Rot3()),"unrobust observation accepted");
  require(g.addAuditedGnssYawFactor(measurement(1.151,target),Rot3()),"true heading failed buffer");
  require(!g.addAuditedGnssYawFactor(measurement(1.151,target),Rot3()),"duplicate accepted");
  require(!g.addAuditedGnssYawFactor(measurement(1.14,target),Rot3()),"out of order accepted");
  const double after=active.updateYaw();
  near(base,0.,.005,"no-heading baseline unexpectedly rotated");
  require(std::abs(e3::wrap(after-target))<.04 && std::abs(after-base)>.04,"buffered yaw did not correct actual optimized HF graph state");
  std::cout<<"E3 graph posterior: baseline="<<base<<" target="<<target<<" optimized="<<after<<" rad\n";
  // A measurement near an old graph key but beyond smoother delay must not be buffered.
  Replay stale(220);
  require(!stale.manager->addAuditedGnssYawFactor(measurement(1.04,target),Rot3()),"stale accepted");
  std::cout<<"E3 strict association/actual posterior PASS\n";
}
int main(){
  try{geometric_contract();graph_contract();}
  catch(const std::exception& e){std::cerr<<"E3 FAIL: "<<e.what()<<'\n';return 1;}
  return 0;
}
