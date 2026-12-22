// Isolated ROS2 consumer for real sensor messages; no direct tape input, GNSS or production topic.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <vector>
#include <cstdint>
#include <map>
#include <numeric>
#include <regex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <nlohmann/json.hpp>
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
using Json=nlohmann::json;
using Odom=nav_msgs::msg::Odometry;
using Imu=sensor_msgs::msg::Imu;
using Msg=std_msgs::msg::String;
using Stamped=geometry_msgs::msg::PoseStamped;
Ns stamp(const builtin_interfaces::msg::Time& t){check(t.sec>=0 && t.nanosec<1000000000,"invalid stamp");return Ns(t.sec)*1000000000+t.nanosec;}
void setstamp(builtin_interfaces::msg::Time& t,Ns n){t.sec=n/1000000000;t.nanosec=n%1000000000;}
Ns jstamp(const Json& j){auto s=j.get<std::string>();check(std::regex_match(s,std::regex("[1-9][0-9]{0,18}")),"bad ns");return std::stoll(s);}
Pose makePose(double x,double y,double z,double qx,double qy,double qz,double w){
  Eigen::Quaterniond q(w,qx,qy,qz);check(std::abs(q.norm()-1)<.002,"invalid quaternion");
  Pose p=Pose::Identity();p.linear()=q.normalized().toRotationMatrix();p.translation()=Eigen::Vector3d(x,y,z);
  check(p.matrix().allFinite(),"invalid pose");return p;
}
Pose pose(const geometry_msgs::msg::Pose& p){return makePose(p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w);}
Pose jpose(const Json& j){check(j.is_array()&&j.size()==7,"pose array");return makePose(j[0],j[1],j[2],j[3],j[4],j[5],j[6]);}
void poseOut(std::ostream& os,Ns n,const Pose& p){
  check(p.matrix().allFinite(),"nonfinite pose");Eigen::Quaterniond q(p.linear());q.normalize();
  os<<std::setprecision(17)<<n<<","<<p.translation().x()<<","<<p.translation().y()<<","<<p.translation().z()<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"\n";
}
class Consumer final:public rclcpp::Node {
  std::string arm_,prefix_;Json lock_;Fixture f_;
  std::shared_ptr<GraphConfig> cfg_;
  std::shared_ptr<SafeIntegratedNavState> st_;
  std::shared_ptr<SafeNavStateWithCovarianceAndBias> opt_;
  V6 received_,map_sigma_,lio_sigma_;
  Ns origin_=0,now_=0,init_=0,approval_=0,lastlio_=0,lastmap_=0,lastopt_=0;
  int ticks_=0,nl_=0,nm_=0,np_=0,no_=0;
  bool initialized_=false,graph_=false;
  Pose lastlocal_=Pose::Identity(),seed_=Pose::Identity();
  std::vector<Pose> early_lio_;std::vector<Eigen::Vector3d> early_acc_;std::vector<double> early_gyro_;
  std::optional<Odom> pending_;
  std::optional<Ns> diagnostic_status_;
  std::ofstream prop_,optfile_,dispatch_;
  rclcpp::Publisher<Msg>::SharedPtr ack_;
  rclcpp::Publisher<Stamped>::SharedPtr prop_pub_,opt_pub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Odom>::SharedPtr lio_sub_,map_sub_;
  rclcpp::Subscription<Msg>::SharedPtr status_sub_,init_sub_,finish_sub_;
  double rt(Ns n){return 1.+double(n-origin_)*1e-9;}
  Ns absns(double t){return origin_+Ns(std::llround((t-1.)*1e9));}
  void ack(const std::string& text){Msg m;m.data=text;ack_->publish(m);}
  void ack(const std::string& what,Ns n){ack(what+","+std::to_string(n));}
  void reject(Ns n,const std::string& why){std::cout<<"C0B3_REJECT,"<<n<<","<<why<<std::endl;ack("reject,"+std::to_string(n)+","+why);}
  void publishPose(const rclcpp::Publisher<Stamped>::SharedPtr& pub,Ns n,const Pose& p){
    Stamped m;setstamp(m.header.stamp,n);m.header.frame_id="prior_map";
    auto& v=m.pose;Eigen::Quaterniond q(p.linear());q.normalize();v.position.x=p.translation().x();v.position.y=p.translation().y();v.position.z=p.translation().z();
    v.orientation.x=q.x();v.orientation.y=q.y();v.orientation.z=q.z();v.orientation.w=q.w();pub->publish(m);
  }
  void onImu(const Imu& m){
    Ns n=stamp(m.header.stamp);check(n>now_&&m.header.frame_id=="livox_imu","IMU order/frame");
    Eigen::Vector3d a(m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z),g(m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z);
    check(a.allFinite()&&g.allFinite(),"IMU finite");if(!ticks_)origin_=n;now_=n;++ticks_;
    if(!initialized_){early_acc_.push_back(a);early_gyro_.push_back(g.norm());check(early_acc_.size()<=2000,"startup timeout");}
    f_.addCoreImuMeasurementAndGetState(a,g,rt(n),st_,opt_,received_);
    if(f_.isGraphInited()&&st_){
      if(!graph_){auto p=st_->getT_W_Ik();check((p.translation()-seed_.translation()).norm()<.1,"map init position mismatch");check(Eigen::AngleAxisd(p.linear().transpose()*seed_.linear()).angle()<2*std::acos(-1.)/180,"map init orientation");graph_=true;}
      check(absns(st_->getTimeK())==n,"propagated stamp mismatch");
      const Pose propagated=st_->getT_W_Ik();poseOut(prop_,n,propagated);publishPose(prop_pub_,n,propagated);++np_;
      if(opt_&&absns(opt_->getTimeK())>lastopt_){
        lastopt_=absns(opt_->getTimeK());check(lastopt_<=n&&opt_->getPoseCovariance().allFinite(),"optimized state");
        const Pose optimized=opt_->getT_W_Ik();poseOut(optfile_,lastopt_,optimized);publishPose(opt_pub_,lastopt_,optimized);++no_;
      }
    }
    ack("imu",n);
  }
  void onLio(const Odom& m){
    Ns n=stamp(m.header.stamp);check(m.header.frame_id=="lio_world"&&m.child_frame_id=="imu"&&n>lastlio_&&now_-n>=50000000&&now_-n<=61000000,"LIO time/frame");
    if(pending_){reject(stamp(pending_->header.stamp),"unpaired");pending_.reset();}
    diagnostic_status_.reset();lastlio_=n;lastlocal_=pose(m.pose.pose);
    if(!initialized_)early_lio_.push_back(lastlocal_);
    if(graph_&&n>approval_){
      f_.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",rt(n),lastlocal_,"lio_world",lio_sigma_));
      dispatch_<<"lio,"<<n<<","<<now_<<"\n";++nl_;
    }
    ack("lio",n);
  }
  void onInit(const Msg& m){
    auto j=Json::parse(m.data);Ns src=jstamp(j.at("source_ns")),approval=jstamp(j.at("approval_ns"));
    check(!initialized_&&f_.areRollAndPitchInited()&&src==lastlio_&&approval==src+50000000&&now_>=approval&&now_-approval<=11000000,"causal approval");
    check(j.at("map_id")==lock_.at("map_id")&&j.at("map_sha256")==lock_.at("map_sha256")&&j.at("seed_sha256")==lock_.at("startup_seed_sha256")&&j.at("diagnostic_only")==true,"approval identity");
    Pose mo=jpose(j.at("map_odom")),mi=jpose(j.at("map_imu"));check((mo*lastlocal_).matrix().isApprox(mi.matrix(),1e-8),"approval pose");
    check((mo.linear()*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()<1e-6,"map gravity gauge");
    check(early_lio_.size()>=5&&early_acc_.size()>100,"startup coverage");
    for(auto& p:early_lio_){check((p.translation()-early_lio_.front().translation()).norm()<=.1,"moving startup");check(Eigen::AngleAxisd(early_lio_.front().linear().transpose()*p.linear()).angle()<=std::acos(-1.)/180,"rotating startup");}
    std::sort(early_gyro_.begin(),early_gyro_.end());check(early_gyro_[early_gyro_.size()/2]<=.1,"gyro startup");
    Eigen::Vector3d avg=Eigen::Vector3d::Zero();double mean=0.,sq=0.;
    for(auto& a:early_acc_){avg+=a;mean+=a.norm();sq+=a.squaredNorm();}
    double count=early_acc_.size();mean/=count;sq/=count;
    check(std::sqrt(std::max(0.,sq-mean*mean))<=.3&&avg.norm()>1.,"acc startup");
    check((mi.linear()*avg.normalized()).z()>=std::cos(2*std::acos(-1.)/180),"gravity mismatch");
    check(f_.initWorldFrameToFixedFrameTransform(mo,"lio_world"),"LIO registration failed");
    check(f_.initHeadingAndPosition(obs("MapInit",rt(now_),mi,"prior_map",map_sigma_)),"HF map init");
    f_.addUnaryPose3AbsoluteMeasurement(obs("LioAbsolute",rt(now_),lastlocal_,"lio_world",lio_sigma_));
    initialized_=true;approval_=approval;seed_=mi;init_=now_;
    std::cout<<"C0B3_INIT,"<<arm_<<","<<init_<<","<<src<<std::endl;ack("init",now_);
  }
  void consume(){
    if(!pending_||!diagnostic_status_)return;
    Ns n=stamp(pending_->header.stamp);if(n!=*diagnostic_status_)return;
    check(graph_&&arm_!="map_off"&&n==lastlio_&&n>lastmap_&&n>approval_&&now_-n<=61000000,"candidate causality");
    f_.addUnaryPose3AbsoluteMeasurement(obs("MapAbsolute",rt(n),pose(pending_->pose.pose),"prior_map",map_sigma_));
    dispatch_<<"map,"<<n<<","<<now_<<"\n";++nm_;lastmap_=n;pending_.reset();diagnostic_status_.reset();ack("map",n);
  }
  void onMap(const Odom& m){
    Ns n=stamp(m.header.stamp);
    if(m.header.frame_id!="prior_map"||m.child_frame_id!="imu"){reject(n,"frame");return;}
    for(size_t i=0;i<36;++i){double v=i%7==0?(i/7<3?.25:std::pow(10*std::acos(-1.)/180,2)):0.;if(!std::isfinite(m.pose.covariance[i])||std::abs(m.pose.covariance[i]-v)>1e-10){reject(n,"covariance");return;}}
    if(n>now_){reject(n,"future");return;}
    if(now_-n>61000000){reject(n,"stale");return;}
    if(n<=lastmap_||(pending_&&stamp(pending_->header.stamp)==n)){reject(n,"duplicate");return;}
    if(!graph_||n!=lastlio_||now_-n<50000000||n<=approval_||arm_=="map_off"){reject(n,"gate");return;}
    try{pose(m.pose.pose);}catch(const std::exception&){reject(n,"pose");return;}
    pending_=m;consume();
  }
  void onStatus(const Msg& m){
    auto j=Json::parse(m.data);Ns n=jstamp(j.at("stamp_ns"));auto why=j.at("reason").get<std::string>();
    check(j.at("hf_eligible")==false&&n==lastlio_,"status provenance");
    if(why=="diagnostic_pose"){
      check(std::regex_match(j.at("source_cloud_sha256").get<std::string>(),std::regex("[0-9a-f]{64}")),"status source SHA");
      diagnostic_status_=n;consume();
    }else if(pending_&&stamp(pending_->header.stamp)==n){reject(n,"status_rejected");pending_.reset();}
    ack("status,"+std::to_string(n)+","+why);
  }
  void finish(const Msg&){
    check(!pending_&&ticks_==12017&&nl_==540&&nm_==(arm_=="map_off"?0:arm_=="drop"?44:54)&&np_>10000&&no_>20,"incomplete DDS");
    std::cout<<"C0B3_RESULT,"<<arm_<<","<<ticks_<<","<<nl_<<","<<nm_<<","<<np_<<","<<no_<<","<<lastopt_<<","<<init_<<std::endl;
    prop_.flush();optfile_.flush();dispatch_.flush();ack("finished");done=true;
  }
 public:
  bool done=false;
  Consumer(std::string arm,std::string prefix,std::string out,std::string cfg):Node("hf_diagnostic_"+arm),arm_(arm),prefix_(prefix),prop_(out+"/propagated.csv"),optfile_(out+"/optimized.csv"),dispatch_(out+"/dispatch.csv"){
    check(arm=="map_off"||arm=="clean"||arm=="drop","arm");
    check(prefix=="/v2/map_c0b3/"+arm,"diagnostic namespace");
    std::ifstream in(cfg);in>>lock_;
    check(lock_.at("gnss_enabled")==false&&lock_.at("promotion")==false,"isolated config");
    check(prop_&&optfile_&&dispatch_,"output open");
    prop_<<"stamp_ns,x,y,z,qx,qy,qz,qw\n";optfile_<<"stamp_ns,x,y,z,qx,qy,qz,qw\n";dispatch_<<"type,source_ns,delivery_ns\n";
    cfg_=std::make_shared<GraphConfig>();auto c=cfg_;
    c->imuRate_=200.;c->createStateEveryNthImuMeasurement_=5;c->imuBufferLength_=800;
    c->useImuSignalLowPassFilter_=false;c->estimateGravityFromImuFlag_=false;c->gravityMagnitude_=9.806;c->realTimeSmootherLag_=2.;
    c->realTimeSmootherUseCholeskyFactorizationFlag_=false;c->centerMeasurementsAtKeyframePositionBeforeAlignmentFlag_=true;
    c->optimizeReferenceFramePosesWrtWorldFlag_=true;c->optimizeExtrinsicSensorToSensorCorrectedOffsetFlag_=false;
    c->minOptimizationFrequency_=1.;c->maxOptimizationFrequency_=10.;
    c->accNoiseDensity_=.03;c->gyroNoiseDensity_=.003;c->accBiasRandomWalkNoiseDensity_=.001;c->gyroBiasRandomWalkNoiseDensity_=.0001;
    f_.setup(c,std::make_shared<Frames>());
    double rad=10*std::acos(-1.)/180;map_sigma_<<rad,rad,rad,.5,.5,.5;lio_sigma_<<.03,.03,.03,.1,.1,.15;
    auto q=rclcpp::QoS(32).reliable();ack_=create_publisher<Msg>(prefix+"/ack",q);
    prop_pub_=create_publisher<Stamped>(prefix+"/fused_pose",q);opt_pub_=create_publisher<Stamped>(prefix+"/optimized_pose",q);
    imu_sub_=create_subscription<Imu>(prefix+"/imu",q,[this](Imu::ConstSharedPtr m){onImu(*m);});
    lio_sub_=create_subscription<Odom>(prefix+"/lio_state",q,[this](Odom::ConstSharedPtr m){onLio(*m);});
    map_sub_=create_subscription<Odom>(prefix+"/pose_candidate",q,[this](Odom::ConstSharedPtr m){onMap(*m);});
    status_sub_=create_subscription<Msg>(prefix+"/status",q,[this](Msg::ConstSharedPtr m){onStatus(*m);});
    init_sub_=create_subscription<Msg>(prefix+"/seed",q,[this](Msg::ConstSharedPtr m){onInit(*m);});
    finish_sub_=create_subscription<Msg>(prefix+"/finish",q,[this](Msg::ConstSharedPtr m){finish(*m);});
  }
};
int main(int argc,char** argv){
 try{
  check(argc==5,"arm prefix output gate_config");rclcpp::init(0,nullptr);
  auto n=std::make_shared<Consumer>(argv[1],argv[2],argv[3],argv[4]);rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(n);
  while(rclcpp::ok()&&!n->done){ex.spin_once(std::chrono::milliseconds(20));}
  bool done=n->done;std::this_thread::sleep_for(std::chrono::milliseconds(300));ex.remove_node(n);n.reset();rclcpp::shutdown();return done?0:1;
 }catch(const std::exception& e){std::cerr<<"C0B3_ERROR "<<e.what()<<std::endl;if(rclcpp::ok())rclcpp::shutdown();return 1;}
}
