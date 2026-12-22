// Real sensor tape and frozen map candidates on native HF API; offline diagnostic, not runtime or accuracy qualification.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <vector>
#include <cstdint>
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
  const V6 align=(V6()<<.05,.05,.1,.3,.3,.5).finished(),walk=(V6()<<.005,.005,.01,.03,.03,.05).finished();
  return Obs(name,10,"imu","imu_corrected",RobustNorm::None(),t,10.,T,sigma,frame,"prior_map",align,walk);
}
using Ns=std::int64_t;
struct PoseRow {Ns n; Pose p;};
struct ImuRow {Ns n; Eigen::Vector3d a,g;};
PoseRow readPose(std::istream& in){
  PoseRow r;double x,y,z,w,qx,qy,qz;
  check(bool(in>>r.n>>x>>y>>z>>qx>>qy>>qz>>w),"invalid pose row");
  Eigen::Quaterniond q(w,qx,qy,qz);check(std::abs(q.norm()-1)<.002,"invalid q");
  r.p=Pose::Identity();r.p.linear()=q.normalized().toRotationMatrix();r.p.translation()=Eigen::Vector3d(x,y,z);
  check(r.p.matrix().allFinite(),"invalid matrix");return r;
}
std::vector<PoseRow> loadPose(const std::string& p){
  std::ifstream in(p);check(bool(in),"missing pose file");std::vector<PoseRow> rows;
  while(in>>std::ws && in.peek()!=EOF){auto r=readPose(in);check(rows.empty()||r.n>rows.back().n,"pose order");rows.push_back(r);}
  return rows;
}
void poseOut(std::ostream& os,Ns n,const Pose& p){
  check(p.matrix().allFinite(),"nonfinite pose");Eigen::Quaterniond q(p.linear());q.normalize();
  os<<std::setprecision(17)<<n<<","<<p.translation().x()<<","<<p.translation().y()<<","<<p.translation().z()<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"\n";
}
int main(int argc,char** argv){
 try{
  check(argc==4,"pass arm input_dir output_dir");
  std::string arm(argv[1]),inpath(argv[2]),out(argv[3]);
  check(arm=="map_off"||arm=="clean"||arm=="drop"||arm=="clean_loose","bad arm");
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
  Ns origin,approval,approved_sample;std::ifstream seed(inpath+"/seed.txt");
  check(bool(seed>>origin>>approval>>approved_sample),"bad seed receipt");
  const Pose T_M_O=readPose(seed).p,T_M_I=readPose(seed).p,T_O_I=readPose(seed).p;
  check((T_M_O*T_O_I).matrix().isApprox(T_M_I.matrix(),1e-8),"seed transform");
  check(approved_sample+50000000==approval,"noncausal approval");
  auto local=loadPose(inpath+"/local.txt"),map=loadPose(inpath+"/"+arm+".txt");
  check(local.size()==581 && map.size()==(arm=="map_off"?0:arm=="drop"?44:54),"arm inputs");
  const double pi=std::acos(-1.),s=arm=="clean_loose"?2.:1.;
  const V6 map_sigma=(V6()<<s*10*pi/180,s*10*pi/180,s*10*pi/180,s*.5,s*.5,s*.5).finished();
  const V6 lio_sigma=(V6()<<.03,.03,.03,.1,.1,.15).finished();
  std::ifstream imu(inpath+"/imu.txt");check(bool(imu),"missing imu");
  std::ofstream prop(out+"/propagated.csv"),optimized(out+"/optimized.csv"),dispatch(out+"/dispatch.csv");
  check(bool(prop)&&bool(optimized)&&bool(dispatch),"output open");
  prop<<"stamp_ns,x,y,z,qx,qy,qz,qw\n";optimized<<"stamp_ns,x,y,z,qx,qy,qz,qw\n";
  dispatch<<"type,source_ns,delivery_ns\n";
  auto rt=[origin](Ns n){return 1.+double(n-origin)*1e-9;};
  auto absns=[origin](double t){return origin+Ns(std::llround((t-1.)*1e9));};
  std::shared_ptr<SafeIntegratedNavState> st;std::shared_ptr<SafeNavStateWithCovarianceAndBias> opt;V6 received;
  Ns previous=0,lastopt=0,init_at=0;int ticks=0,nl=0,nm=0,np=0,no=0;size_t li=0,mi=0;
  bool initialized=false,graph_checked=false;
  auto start=std::chrono::steady_clock::now();
  ImuRow row;
  while(imu>>row.n>>row.a.x()>>row.a.y()>>row.a.z()>>row.g.x()>>row.g.y()>>row.g.z()){
    check(row.n>previous && row.a.allFinite() && row.g.allFinite(),"imu order or data");
    if(!ticks){check(row.n==origin,"origin mismatch");start=std::chrono::steady_clock::now();}
    std::this_thread::sleep_until(start+std::chrono::nanoseconds(row.n-origin));
    previous=row.n;++ticks;const double now=rt(row.n);
    f.addCoreImuMeasurementAndGetState(row.a,row.g,now,st,opt,received);
    if(!initialized && row.n>=approval){
      check(row.n-approval<=11000000 && f.areRollAndPitchInited(),"causal gravity/seed");
      check(f.initWorldFrameToFixedFrameTransform(T_M_O,"lio_world"),"LIO registration failed");
      check(f.initHeadingAndPosition(obs("MapInit",now,T_M_I,"prior_map",map_sigma)),"map init failed");
      f.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",now,T_O_I,"lio_world",lio_sigma)); // valid pre-graph measurement, not replayed factor
      initialized=true;init_at=row.n;
      std::cout<<"C0B2_INIT,"<<arm<<","<<init_at<<","<<approved_sample<<std::endl;
    }
    if(f.isGraphInited()&&st){
      if(!graph_checked){
        const Pose p=st->getT_W_Ik();
        check((p.translation()-T_M_I.translation()).norm()<.1,"map init position mismatch");
        check(Eigen::AngleAxisd(p.linear().transpose()*T_M_I.linear()).angle()<2*pi/180,"map init orientation mismatch");
        graph_checked=true;
      }
      check(absns(st->getTimeK())==row.n,"propagated stamp mismatch");
      poseOut(prop,row.n,st->getT_W_Ik());++np;
      if(opt && absns(opt->getTimeK())>lastopt){
        lastopt=absns(opt->getTimeK());
        check(lastopt<=row.n && opt->getPoseCovariance().allFinite(),"optimized state receipt");
        poseOut(optimized,lastopt,opt->getT_W_Ik());++no;
      }
    }
    // Same sensor tape and deterministic delayed order for all arms (LIO first).
    while(li<local.size() && local[li].n+50000000<=row.n){
      auto &v=local[li++];
      if(v.n<=approval)continue;
      check(graph_checked,"LIO arrived before graph init");
      check(row.n-v.n<=61000000,"late LIO event");
      f.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",rt(v.n),v.p,"lio_world",lio_sigma));
      dispatch<<"lio,"<<v.n<<","<<row.n<<"\n";++nl;
    }
    while(mi<map.size() && map[mi].n+50000000<=row.n){
      auto &v=map[mi++];check(graph_checked&&v.n>approval&&row.n-v.n<=61000000,"noncausal map event");
      f.addUnaryPose3AbsoluteMeasurement(obs("MapAbsolute",rt(v.n),v.p,"prior_map",map_sigma));
      dispatch<<"map,"<<v.n<<","<<row.n<<"\n";++nm;
    }
  }
  check(imu.eof()&&initialized&&graph_checked&&ticks==12017&&nl==540&&mi==map.size()&&nm==int(map.size()),"incomplete replay");
  check(np>10000 && no>20 && lastopt>local.back().n-250000000,"incomplete optimized outputs");
  std::cout<<"C0B2_RESULT,"<<arm<<","<<ticks<<","<<nl<<","<<nm<<","<<np<<","<<no<<","<<lastopt<<","<<init_at<<std::endl;
  return 0;
 }catch(const std::exception& e){std::cerr<<"C0B2_ERROR "<<e.what()<<std::endl;return 1;}
}
