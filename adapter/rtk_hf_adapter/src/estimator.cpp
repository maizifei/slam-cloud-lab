#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include "holistic_fusion_ros2/HolisticFusionRos2.h"
#include "holistic_fusion/measurements/UnaryMeasurementXDAbsolute.h"

using namespace holistic_fusion;
using V3 = Eigen::Vector3d;
using V6 = Eigen::Matrix<double,6,1>;
using Pose = Eigen::Isometry3d;
using Fix = sensor_msgs::msg::NavSatFix;
using Odom = nav_msgs::msg::Odometry;
constexpr double pi = 3.14159265358979323846;
double stamp(const builtin_interfaces::msg::Time& t) { return t.sec + 1e-9*t.nanosec; }
Pose pose(const Odom& msg) {
  const auto& p=msg.pose.pose;
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
  if (!q.coeffs().allFinite() || q.norm()<1e-9) throw std::runtime_error("invalid odometry quaternion");
  Pose T=Pose::Identity(); T.linear()=q.normalized().toRotationMatrix();
  T.translation()=V3(p.position.x,p.position.y,p.position.z);
  if(!T.matrix().allFinite()) throw std::runtime_error("invalid odometry position");
  return T;
}
struct Transforms : StaticTransforms {
  bool findTransformations() override { return true; }
};
struct Geo {
  bool valid=false; V3 origin, ecef0; Eigen::Matrix3d R;
  static V3 ecef(double lat,double lon,double h) {
    constexpr double a=6378137., e2=6.6943799901413165e-3;
    double p=lat*pi/180., l=lon*pi/180., N=a/std::sqrt(1-e2*std::sin(p)*std::sin(p));
    return V3((N+h)*std::cos(p)*std::cos(l),(N+h)*std::cos(p)*std::sin(l),(N*(1-e2)+h)*std::sin(p));
  }
  V3 enu(const Fix& f) {
    if(!valid) {
      origin=V3(f.latitude,f.longitude,f.altitude); ecef0=ecef(f.latitude,f.longitude,f.altitude);
      double p=f.latitude*pi/180., l=f.longitude*pi/180.;
      R << -sin(l),cos(l),0, -sin(p)*cos(l),-sin(p)*sin(l),cos(p), cos(p)*cos(l),cos(p)*sin(l),sin(p);
      valid=true;
    }
    return R*(ecef(f.latitude,f.longitude,f.altitude)-ecef0);
  }
};
struct Pair { double t; V3 w,e; };
struct Fit { double yaw=0, rmse=0, span=0; V3 trans=V3::Zero(); bool valid=false; };
Fit fit(const std::deque<Pair>& p,size_t b,size_t e) {
  Fit f; if(e-b<3) return f;
  V3 w=V3::Zero(),z=V3::Zero();
  for(size_t i=b;i<e;i++){w+=p[i].w;z+=p[i].e;}
  w/=double(e-b);z/=double(e-b); double a=0,c=0;
  for(size_t i=b;i<e;i++){
    V3 x=p[i].w-w,y=p[i].e-z; a+=x.head<2>().dot(y.head<2>()); c+=x.x()*y.y()-x.y()*y.x();
    f.span=std::max(f.span,(p[i].w-p[b].w).head<2>().norm());
  }
  if(std::hypot(a,c)<1e-8 || f.span<0.5) return f;
  f.yaw=std::atan2(c,a); auto R=Eigen::AngleAxisd(f.yaw,V3::UnitZ()).toRotationMatrix(); f.trans=z-R*w;
  double err=0;for(size_t i=b;i<e;i++) err+=(p[i].e-R*p[i].w-f.trans).head<2>().squaredNorm();
  f.rmse=std::sqrt(err/double(e-b)); f.valid=true; return f;
}
class Estimator : public HolisticFusionRos2 {
 public:
  Estimator():HolisticFusionRos2("rtk_hf_estimator",rclcpp::NodeOptions()){}
  void start(){
    auto t=std::make_shared<Transforms>();
    staticTransformsPtr_=t;
    antenna_=vec3("adapter.antenna",{0.023,-0.023,0.090});
    base_=vec3("adapter.base",{-0.073,-0.023,-0.172});
    pose_sigma_=vec6("adapter.pose_sigma",{.03,.03,.03,.1,.1,.15});
    align_sigma_=vec6("adapter.align_sigma",{.05,.05,.1,.3,.3,.5});
    walk_=vec6("adapter.walk",{.005,.005,.01,.03,.03,.05});
    min_sigma_=vec3("adapter.min_sigma",{.03,.03,.06});
    fallback_=vec3("adapter.fallback_sigma",{.05,.05,.1});
    min_samples_=declare_parameter("adapter.min_samples",10);
    min_span_=declare_parameter("adapter.min_span",5.);
    max_rmse_=declare_parameter("adapter.max_rmse",.2);
    max_yaw_delta_=declare_parameter("adapter.max_yaw_delta_deg",5.)*pi/180.;
    max_dt_=declare_parameter("adapter.max_dt",.02);
    recovery_=declare_parameter("adapter.recovery",3);
    // Zero preserves the original scheduling; a positive sensor-time delay is an isolated P1 ablation.
    factor_delay_=declare_parameter("adapter.factor_delay_s",0.0);
    if(!std::isfinite(factor_delay_)||factor_delay_<0.||factor_delay_>.2)
      throw std::runtime_error("invalid factor delay");
    lio_huber_=declare_parameter("adapter.lio_huber",3.);
    gnss_huber_=declare_parameter("adapter.gnss_huber",3.);
    if(min_samples_<6||recovery_<1||min_span_<=0||max_dt_<=0||max_rmse_<=0)throw std::runtime_error("invalid adapter parameters");
    const auto dir=declare_parameter("adapter.output_dir",std::string("evidence"));
    std::filesystem::create_directories(dir); outdir_=dir;
    lio_.open(dir+"/lio_local.tum"); local_.open(dir+"/hf_local.tum"); global_.open(dir+"/traj_online.txt");
    diag_.open(dir+"/events.csv"); diag_<<std::setprecision(15)<<"timestamp,event,value\n";
    optimized_.open(dir+"/hf_optimized.tum");
    odom_.open(dir+"/hf_odom.tum"); world_odom_.open(dir+"/hf_world_odom.tum");
    states_.open(dir+"/optimized_state.csv");
    alignment_.open(dir+"/reference_alignment.csv");
    states_<<std::setprecision(17)<<"timestamp,report_timestamp,bax,bay,baz,bgx,bgy,bgz,pose_cov0,pose_cov1,pose_cov2,pose_cov3,pose_cov4,pose_cov5,vel_cov0,vel_cov1,vel_cov2\n";
    alignment_<<std::setprecision(17)<<"timestamp,report_timestamp,tx,ty,tz,qx,qy,qz,qw,keyframe_cov0,keyframe_cov1,keyframe_cov2,keyframe_cov3,keyframe_cov4,keyframe_cov5\n";
    if(!lio_||!local_||!global_||!diag_||!optimized_||!odom_||!world_odom_||!states_||!alignment_)
      throw std::runtime_error("open diagnostic output failed");
    HolisticFusionRos2::setup(t);
    Pose a=Pose::Identity(),b=Pose::Identity(); a.translation()=antenna_;b.translation()=base_;
    t->set_T_frame1_frame2_andInverse("imu","gnss_antenna",a);
    t->set_T_frame1_frame2_andInverse("imu","base_center",b);
    odom_sub_=create_subscription<Odom>("/lio/odom",rclcpp::QoS(100).best_effort(),[this](Odom::ConstSharedPtr m){
      double ts=stamp(m->header.stamp);if(ts<=last_lio_)return;last_lio_=ts;
      Pose T=pose(*m);write(lio_,ts,T); ++lio_count_;
      if(!areRollAndPitchInited())return;
      if(!areYawAndPositionInited())initHeadingAndPositionAsIdentity();
      if(factor_delay_>0. && isGraphInited()){
        pending_lio_.emplace_back(ts,T);
        if(pending_lio_.size()>200) throw std::runtime_error("LIO scheduling queue overflow");
        drainLio();
      }else submitLio(ts,T);
    });
    gnss_sub_=create_subscription<Fix>("/rtk/fixed",rclcpp::QoS(100).best_effort(),[this](Fix::ConstSharedPtr m){
      if(!std::isfinite(m->latitude)||!std::isfinite(m->longitude)||!std::isfinite(m->altitude))return;
      double ts=stamp(m->header.stamp);if(ts<=last_fix_)return;
      V3 enu=geo_.enu(*m);
      bool continuous=ts-last_fix_<=.25 && (enu-last_enu_).norm()<2.;
      consecutive_=continuous?consecutive_+1:1;last_fix_=ts;last_enu_=enu;
      if(consecutive_<recovery_)return;
      pending_.push_back({ts,enu,*m}); if(pending_.size()>100)pending_.pop_front();
      processFixes();
    });
    global_pub_=create_publisher<Odom>("/rtk/fused_enu",10);
  }
  ~Estimator() override {
    std::ofstream s(outdir_+"/adapter_summary.json");
    s<<"{\"lio_received\":"<<lio_count_<<",\"lio_submitted\":"<<lio_submitted_<<",\"gnss_submitted\":"<<gnss_submitted_<<",\"global_samples\":"<<global_count_<<",\"heading_locked\":"<<(locked_?"true":"false")<<"}\n";
  }
 protected:
  void publishState(const std::shared_ptr<SafeIntegratedNavState>& st,
                    const std::shared_ptr<SafeNavStateWithCovarianceAndBias>& opt) override {
    if(!isGraphInited())return;
    double ts=st->getTimeK();Pose T=st->getT_W_Ik();
    if(!T.matrix().allFinite())throw std::runtime_error("nonfinite HF pose");
    if(!history_.empty()&&ts<=history_.back().first)return;
    history_.push_back({ts,T});
    while(history_.size()>2 && ts-history_.front().first>3.)history_.pop_front();
    drainLio();
    processFixes();
    recordOptimized(opt,ts);
    if(ts-last_export_<.049)return; last_export_=ts;
    write(local_,ts,T);
    write(odom_,ts,st->getT_O_Ik_gravityAligned());
    write(world_odom_,ts,st->getT_W_O());
    if(locked_){
      Pose G=E_W_*T;G.translation()+=G.linear()*base_;
      write(global_,ts,G);++global_count_;
      Odom msg; msg.header.stamp=rclcpp::Time(static_cast<int64_t>(ts*1e9));msg.header.frame_id="enu";msg.child_frame_id="base_center";
      auto& p=msg.pose.pose;const auto q=Eigen::Quaterniond(G.linear());
      p.position.x=G.translation().x();p.position.y=G.translation().y();p.position.z=G.translation().z();
      p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();p.orientation.w=q.w();global_pub_->publish(msg);
    }
  }
 private:
  V3 vec3(const std::string& key,std::vector<double> d){auto v=declare_parameter(key,d);if(v.size()!=3)throw std::runtime_error(key);return Eigen::Map<V3>(v.data());}
  V6 vec6(const std::string& key,std::vector<double> d){auto v=declare_parameter(key,d);if(v.size()!=6)throw std::runtime_error(key);return Eigen::Map<V6>(v.data());}
  static void write(std::ofstream& f,double t,const Pose& T){
    Eigen::Quaterniond q(T.linear()); f<<std::fixed<<std::setprecision(9)<<t<<" "<<T.translation().transpose()<<" "<<q.x()<<" "<<q.y()<<" "<<q.z()<<" "<<q.w()<<"\n";f.flush();
  }
  template<class Derived>
  static void csvVector(std::ofstream& f,const Eigen::MatrixBase<Derived>& v){
    for(Eigen::Index i=0;i<v.size();++i)f<<","<<v(i);
  }
  void recordOptimized(const std::shared_ptr<SafeNavStateWithCovarianceAndBias>& opt,double report_t){
    if(!opt||opt->getTimeK()<=last_opt_)return;
    const double t=opt->getTimeK(); last_opt_=t;
    write(optimized_,t,opt->getT_W_Ik());
    states_<<t<<","<<report_t;
    csvVector(states_,opt->getAccelerometerBias()); csvVector(states_,opt->getGyroscopeBias());
    csvVector(states_,opt->getPoseCovariance().diagonal()); csvVector(states_,opt->getVelocityCovariance().diagonal());
    states_<<"\n";
    const auto& map=opt->getReferenceFrameTransforms().getTransformsMap();
    const auto pair=std::make_pair(std::string("hf_world"),std::string("lio_world"));
    const auto a=map.find(pair);
    // GraphManager has already removed the reference-keyframe centering offset from this pose.
    // Its covariance is the original keyframe covariance (not recentered).
    if(a!=map.end()){
      Eigen::Quaterniond q(a->second.linear());
      alignment_<<t<<","<<report_t;
      csvVector(alignment_,a->second.translation()); csvVector(alignment_,q.coeffs());
      const auto& cov=opt->getReferenceFrameTransformsCovariance().getTransformsMap();
      const auto c=cov.find(pair);
      if(c!=cov.end())csvVector(alignment_,c->second.diagonal());
      else for(int i=0;i<6;++i)alignment_<<",nan";
      alignment_<<"\n";
    }
  }
  void submitLio(double t,const Pose& T){
    UnaryMeasurementXDAbsolute<Pose,6> obs("LioAbsolute",10,"imu","imu_corrected",
      RobustNorm::Huber(lio_huber_),t,10.,T,pose_sigma_,"lio_world","hf_world",align_sigma_,walk_);
    addUnaryPose3AbsoluteMeasurement(obs);
    if(isGraphInited())++lio_submitted_;
  }
  void drainLio(){
    while(!pending_lio_.empty()&&!history_.empty()&&pending_lio_.front().first+factor_delay_<=history_.back().first){
      auto a=pending_lio_.front();pending_lio_.pop_front();submitLio(a.first,a.second);
    }
  }
  void processFixes(){
    while(!pending_.empty()&&!history_.empty()&&pending_.front().t+factor_delay_<=history_.back().first){
      auto g=pending_.front();pending_.pop_front();
      auto it=std::lower_bound(history_.begin(),history_.end(),g.t,[](const auto& a,double t){return a.first<t;});
      if(it==history_.end()||it==history_.begin())continue;
      const auto& a=*std::prev(it);const auto& b=*it;
      if(g.t-a.first>max_dt_||b.first-g.t>max_dt_)continue;
      double alpha=(g.t-a.first)/(b.first-a.first);Pose P=Pose::Identity();
      P.translation()=(1-alpha)*a.second.translation()+alpha*b.second.translation();
      P.linear()=Eigen::Quaterniond(a.second.linear()).slerp(alpha,Eigen::Quaterniond(b.second.linear())).toRotationMatrix();
      V3 w=P*antenna_;
      if(!locked_){
        pairs_.push_back({g.t,w,g.e});
        while(pairs_.size()>2&&g.t-pairs_.front().t>60.)pairs_.pop_front();
        if(pairs_.size()<static_cast<size_t>(min_samples_))continue;
        auto f=fit(pairs_,0,pairs_.size());auto f1=fit(pairs_,0,pairs_.size()/2);auto f2=fit(pairs_,pairs_.size()/2,pairs_.size());
        if(!f.valid||!f1.valid||!f2.valid||f.span<min_span_||f.rmse>max_rmse_||std::abs(std::remainder(f1.yaw-f2.yaw,2*pi))>max_yaw_delta_)continue;
        E_W_.linear()=Eigen::AngleAxisd(f.yaw,V3::UnitZ()).toRotationMatrix(); E_W_.translation()=f.trans; locked_=true;
        std::ofstream o(outdir_+"/enu_origin.json");o<<std::setprecision(15)<<"["<<geo_.origin.x()<<","<<geo_.origin.y()<<","<<geo_.origin.z()<<"]\n";
        std::ofstream tf(outdir_+"/heading_alignment.txt");tf<<std::setprecision(15)<<g.t<<" "<<f.yaw<<" "<<f.rmse<<" "<<f.span<<"\n"<<E_W_.matrix()<<"\n";
        diag_<<g.t<<",heading_locked,"<<f.yaw<<"\n";diag_.flush();
        RCLCPP_INFO(get_logger(),"Motion heading locked: yaw %.3f rad span %.2f rmse %.3f",f.yaw,f.span,f.rmse);
        continue;
      }
      V3 sigma=fallback_;
      Eigen::Matrix3d C;for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=g.msg.position_covariance[3*i+j];
      if(g.msg.position_covariance_type!=Fix::COVARIANCE_TYPE_UNKNOWN && C.allFinite() && C.diagonal().minCoeff()>0){
        C=(C+C.transpose()).eval()*.5;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
        if(es.eigenvalues().minCoeff()>0) {C.diagonal()=C.diagonal().cwiseMax(min_sigma_.cwiseProduct(min_sigma_));C=E_W_.linear().transpose()*C*E_W_.linear();sigma=C.diagonal().cwiseMax(0.).cwiseSqrt();}
      }
      V3 z=E_W_.inverse()*g.e;
      UnaryMeasurementXDAbsolute<V3,3> obs("GNSS_fixed",10,"gnss_antenna","gnss_antenna_corrected",RobustNorm::Huber(gnss_huber_),g.t,10.,z,sigma,"hf_world","hf_world");
      addUnaryPosition3AbsoluteMeasurement(obs);++gnss_submitted_;
      diag_<<std::setprecision(15)<<g.t<<",gnss_submitted,"<<(z-w).norm()<<"\n";diag_.flush();
    }
  }
  struct Pending{double t;V3 e;Fix msg;};
  std::deque<std::pair<double,Pose>> pending_lio_;
  std::deque<Pending> pending_;std::deque<std::pair<double,Pose>> history_;std::deque<Pair> pairs_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;rclcpp::Subscription<Fix>::SharedPtr gnss_sub_;
  rclcpp::Publisher<Odom>::SharedPtr global_pub_;
  std::ofstream lio_,local_,global_,diag_,optimized_,odom_,world_odom_,states_,alignment_;std::string outdir_;Geo geo_;Pose E_W_=Pose::Identity();
  V3 antenna_,base_,min_sigma_,fallback_,last_enu_=V3::Zero();V6 pose_sigma_,align_sigma_,walk_;
  double last_lio_=-1,last_fix_=-1,last_export_=-1,min_span_,max_rmse_,max_yaw_delta_,max_dt_,lio_huber_,gnss_huber_;
  double last_opt_=-1.,factor_delay_=0.;
  int min_samples_,recovery_,consecutive_=0;bool locked_=false;size_t lio_count_=0,lio_submitted_=0,gnss_submitted_=0,global_count_=0;
};
int main(int argc,char**argv){
if(argc==2 && std::string(argv[1])=="--self-test"){
  std::deque<Pair> p; double yaw=.7; Eigen::Matrix3d R=Eigen::AngleAxisd(yaw,V3::UnitZ()).toRotationMatrix();V3 t(10,20,3);
  for(int i=0;i<20;i++){V3 w(i*.4,std::sin(i*.2),i*.01);p.push_back({double(i),w,R*w+t});}
  Fit f=fit(p,0,p.size());if(!f.valid||std::abs(f.yaw-yaw)>1e-9||(f.trans-t).norm()>1e-9||f.rmse>1e-9)return 1;
  std::cout<<"motion heading synthetic test passed"<<std::endl;return 0;
}
rclcpp::init(argc,argv);try{auto n=std::make_shared<Estimator>();n->start();rclcpp::spin(n);n.reset();}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
