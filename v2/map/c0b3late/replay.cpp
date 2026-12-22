// Local-first HF gauge, late fixed-map registration; native diagnostic only.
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
    setWorldFrame("hf_world");setOdomFrame("hf_odom");}
  bool findTransformations() override{return true;}
};
class Fixture final: public HolisticFusionClassic,public HolisticFusionHolistic {};
using Obs=UnaryMeasurementXDAbsolute<Pose,6>;
Obs obs(const std::string& name,double t,const Pose& T,const std::string& frame,const V6& sigma){
  // HF consumes SIGMAS, GTSAM tangent order [rotation, translation].
  const V6 align=(V6()<<.05,.05,.1,.3,.3,.5).finished(),walk=(V6()<<.005,.005,.01,.03,.03,.05).finished();
  return Obs(name,10,"imu","imu_corrected",RobustNorm::None(),t,10.,T,sigma,frame,"hf_world",align,walk);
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
  check(argc==5,"arm input_dir output_dir approval_ns");
  std::string arm(argv[1]),inpath(argv[2]),out(argv[3]);
  check(arm=="map_off"||arm=="clean","arm");
  Ns approval=std::stoll(argv[4]);
  auto cfg=std::make_shared<GraphConfig>();
  cfg->imuRate_=200.;cfg->createStateEveryNthImuMeasurement_=5;cfg->imuBufferLength_=800;
  cfg->useImuSignalLowPassFilter_=false;cfg->estimateGravityFromImuFlag_=false;cfg->gravityMagnitude_=9.806;
  cfg->realTimeSmootherLag_=2.;cfg->realTimeSmootherUseCholeskyFactorizationFlag_=false;
  cfg->centerMeasurementsAtKeyframePositionBeforeAlignmentFlag_=true;cfg->optimizeReferenceFramePosesWrtWorldFlag_=true;
  cfg->optimizeExtrinsicSensorToSensorCorrectedOffsetFlag_=false;cfg->minOptimizationFrequency_=1.;cfg->maxOptimizationFrequency_=10.;
  cfg->accNoiseDensity_=.03;cfg->gyroNoiseDensity_=.003;cfg->accBiasRandomWalkNoiseDensity_=.001;cfg->gyroBiasRandomWalkNoiseDensity_=.0001;
  Fixture f;f.setup(cfg,std::make_shared<Frames>());
  Ns origin,boot,ref;std::ifstream local_seed(inpath+"/local-bootstrap.txt");
  check(bool(local_seed>>origin>>boot>>ref)&&boot==ref+50000000&&approval>boot,"local bootstrap receipt");
  const Pose T_O_I=readPose(local_seed).p;const Pose T_H_O=Pose::Identity();
  const double pi=std::acos(-1.);
  const V6 map_sigma=(V6()<<10*pi/180,10*pi/180,10*pi/180,.5,.5,.5).finished();
  const V6 lio_sigma=(V6()<<.03,.03,.03,.1,.1,.15).finished();
  auto local=loadPose(inpath+"/local.txt");std::vector<PoseRow> map;
  std::ifstream imu(inpath+"/imu.txt");check(bool(imu)&&local.size()==581,"sensor tape");
  std::ofstream lp(out+"/local_world.csv"),mp(out+"/map_world.csv"),op(out+"/optimized_local.csv"),dispatch(out+"/dispatch.csv");
  check(lp&&mp&&op&&dispatch,"output");
  for(auto* s:{&lp,&mp,&op})*s<<"stamp_ns,x,y,z,qx,qy,qz,qw\n";
  dispatch<<"type,source_ns,delivery_ns\n";
  auto rt=[origin](Ns n){return 1.+double(n-origin)*1e-9;};
  auto absns=[origin](double t){return origin+Ns(std::llround((t-1.)*1e9));};
  std::shared_ptr<SafeIntegratedNavState> st;std::shared_ptr<SafeNavStateWithCovarianceAndBias> opt;V6 received;
  Ns previous=0,lastopt=0,init_at=0,registered_at=0;
  int ticks=0,nl=0,nm=0,np=0,nmap=0,no=0;size_t li=0,mi=0;
  bool init=false,graph=false,registered=false;
  Pose T_M_H=Pose::Identity(),T_H_M=Pose::Identity();
  auto start=std::chrono::steady_clock::now();ImuRow row;
  while(imu>>row.n>>row.a.x()>>row.a.y()>>row.a.z()>>row.g.x()>>row.g.y()>>row.g.z()){
    check(row.n>previous&&row.a.allFinite()&&row.g.allFinite(),"imu order/finite");
    if(!ticks){check(row.n==origin,"origin");start=std::chrono::steady_clock::now();}
    std::this_thread::sleep_until(start+std::chrono::nanoseconds(row.n-origin));
    previous=row.n;++ticks;double now=rt(row.n);
    f.addCoreImuMeasurementAndGetState(row.a,row.g,now,st,opt,received);
    if(!init&&row.n>=boot){
      check(row.n-boot<=11000000&&f.areRollAndPitchInited(),"local gravity/bootstrap");
      check(f.initWorldFrameToFixedFrameTransform(T_H_O,"lio_world"),"register lio_world");
      check(f.initHeadingAndPosition(obs("LocalInit",now,T_O_I,"hf_world",lio_sigma)),"local heading/position init");
      f.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",now,T_O_I,"lio_world",lio_sigma));
      init=true;init_at=row.n;std::cout<<"C0LATE_LOCAL_INIT,"<<arm<<","<<init_at<<std::endl;
    }
    if(f.isGraphInited()&&st){
      if(!graph){
        const Pose x=st->getT_W_Ik();check((x.translation()-T_O_I.translation()).norm()<.1,"local init position");
        check(Eigen::AngleAxisd(x.linear().transpose()*T_O_I.linear()).angle()<2*pi/180,"local init orientation");graph=true;
      }
      check(absns(st->getTimeK())==row.n,"local stamp");const Pose current=st->getT_W_Ik();poseOut(lp,row.n,current);++np;
      if(!registered&&row.n>=approval){
        // The approved map seed and candidate file are not opened before the actual scheduled approval.
        check(row.n-approval<=11000000,"late approval tick");
        std::ifstream seed(inpath+"/late-map-seed.txt");Ns proof;check(bool(seed>>proof)&&proof==approval,"approval receipt");
        const Pose T_M_O=readPose(seed).p,T_M_I_ref=readPose(seed).p;
        check((T_M_O*T_O_I).matrix().isApprox(T_M_I_ref.matrix(),1e-8),"map seed geometry");
        T_M_H=T_M_O*T_H_O.inverse();T_H_M=T_M_H.inverse();
        check((T_M_H.linear()*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()<1e-6,"gravity gauge");
        map=loadPose(inpath+"/late-"+arm+".txt");check(map.size()==(arm=="clean"?30:0),"late map count");
        for(const auto& v:map)check(v.n>approval,"backdated map factor");
        registered=true;registered_at=row.n;
        std::ofstream reg(out+"/registration.csv");reg<<"stamp_ns,x,y,z,qx,qy,qz,qw\n";poseOut(reg,row.n,T_M_H);
        std::cout<<"C0LATE_REGISTER,"<<arm<<","<<registered_at<<","<<np<<","<<current.translation().transpose()<<std::endl;
      }
      if(registered){poseOut(mp,row.n,T_M_H*current);++nmap;}
      if(opt&&absns(opt->getTimeK())>lastopt){
        lastopt=absns(opt->getTimeK());check(lastopt<=row.n&&opt->getPoseCovariance().allFinite(),"opt state");
        poseOut(op,lastopt,opt->getT_W_Ik());++no;
      }
    }
    while(li<local.size()&&local[li].n+50000000<=row.n){
      auto& v=local[li++];if(v.n<=boot)continue;check(graph&&row.n-v.n<=61000000,"LIO age");
      f.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",rt(v.n),v.p,"lio_world",lio_sigma));
      dispatch<<"lio,"<<v.n<<","<<row.n<<"\n";++nl;
    }
    while(registered&&mi<map.size()&&map[mi].n+50000000<=row.n){
      auto& v=map[mi++];check(v.n>approval&&row.n-v.n<=61000000,"late map age");
      // Transform fixed-map observation into immutable local HF world. Never reset HF.
      f.addUnaryPose3AbsoluteMeasurement(obs("MapAbsolute",rt(v.n),T_H_M*v.p,"hf_world",map_sigma));
      dispatch<<"map,"<<v.n<<","<<row.n<<"\n";++nm;
    }
  }
  check(imu.eof()&&init&&graph&&registered&&ticks==12017&&nl==540&&nm==int(map.size())&&mi==map.size()&&np>10000&&nmap>1000&&no>20,"incomplete replay");
  std::cout<<"C0LATE_RESULT,"<<arm<<","<<ticks<<","<<nl<<","<<nm<<","<<np<<","<<nmap<<","<<no<<","<<lastopt<<","<<init_at<<","<<registered_at<<std::endl;
  return 0;
 }catch(const std::exception& e){std::cerr<<"C0LATE_ERROR "<<e.what()<<std::endl;return 1;}
}
