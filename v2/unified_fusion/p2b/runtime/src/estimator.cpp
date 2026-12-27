#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <string>
#include <stdexcept>
#include <cmath>
#include "long_alignment.h"
#include "compatibility_profile.h"
#include "fix_admission.h"
#include "standalone_factor_policy.h"
#include "startup_lio_gate.h"
#include "causal_covariance_history.h"
#include "holistic_fusion/core/GraphManager.h"
#include "motion_heading.h"
#include "hf_observation_capabilities.h"
#include "hold_clock.h"
#include "vertical_weight.h"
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
    // C3-B2: override only AFTER causal motion-heading lock. Default identical.
    post_lock_walk_=vec6("adapter.post_lock_walk",std::vector<double>(walk_.data(),walk_.data()+6));
    const auto model=declare_parameter("adapter.reference_walk_rotation_model",std::string("local_diagonal"));
    if(model!="local_diagonal" && model!="gravity_aligned") throw std::runtime_error("invalid reference walk model");
    gravity_aligned_walk_=(model=="gravity_aligned");
    if(gravity_aligned_walk_){
      for(const auto* s : {&walk_,&post_lock_walk_})
        if(!s->allFinite() || s->minCoeff()<=0. || std::abs((*s)(0)-(*s)(1))>1e-12)
          throw std::runtime_error("gravity aligned walk requires positive sigmas and isotropic tilt");
    }
    if(!post_lock_walk_.allFinite() || post_lock_walk_.minCoeff()<0.)
      throw std::runtime_error("invalid post-lock walk");
    min_sigma_=vec3("adapter.min_sigma",{.03,.03,.06});
    fallback_=vec3("adapter.fallback_sigma",{.05,.05,.1});
    min_samples_=declare_parameter("adapter.min_samples",10);
    min_span_=declare_parameter("adapter.min_span",5.);
    max_rmse_=declare_parameter("adapter.max_rmse",.2);
    max_yaw_delta_=declare_parameter("adapter.max_yaw_delta_deg",5.)*pi/180.;
    max_dt_=declare_parameter("adapter.max_dt",.02);
    recovery_=declare_parameter("adapter.recovery",3);
    compatibility_=unified_fusion::select(
        declare_parameter("adapter.gnss_gate_profile",std::string("")),
        declare_parameter("adapter.gnss_rate_hz",0.0));
    quality_.profile=compatibility_.quality;
    const bool synthetic=declare_parameter("adapter.synthetic_gnss_input",false);
    if(synthetic!=(compatibility_.quality==rtk_quality::Profile::Synthetic5Hz))throw std::runtime_error("5 Hz is synthetic-only; explicit input declaration required");
    const auto heading=declare_parameter("adapter.motion_heading_policy",std::string("unweighted_legacy"));
    standalone_=compatibility_.evidence==unified_fusion::FixEvidence::StandaloneCovariance;
    if(standalone_){
      standalone_sigma_cap_=declare_parameter("adapter.standalone_max_sigma_m",unified_fusion::kStandaloneDefaultSigmaCapM);
      if(!std::isfinite(standalone_sigma_cap_)||standalone_sigma_cap_<=0.)throw std::runtime_error("invalid standalone sigma cap in metres");
    }
    if(heading=="covariance_weighted_v1" && standalone_)weighted_heading_=true;
    else if(heading!="unweighted_legacy")throw std::runtime_error("weighted heading requires standalone covariance evidence");
    strict_cov_=declare_parameter("adapter.i2nav_strict_cov",false);
    if(strict_cov_ && compatibility_.evidence!=unified_fusion::FixEvidence::ValidStatusAndCovariance)
      throw std::runtime_error("strict covariance requires valid-status/covariance evidence");
    hold_clock_.outage_s=compatibility_.hold_outage_s;
    // Zero preserves the original scheduling; a positive sensor-time delay is an isolated P1 ablation.
    factor_delay_=declare_parameter("adapter.factor_delay_s",0.0);
    if(!std::isfinite(factor_delay_)||factor_delay_<0.||factor_delay_>.2)
      throw std::runtime_error("invalid factor delay");
    startup_gate_enabled_=(compatibility_.name==std::string("i2nav_1hz_legacy") && factor_delay_==0.);
    alignment_policy_=declare_parameter("adapter.alignment_policy",std::string("baseline"));
    anchor_window_=declare_parameter("adapter.anchor_window_s",60.);
    reserve_fixes_=(alignment_policy_=="split_hold" || alignment_policy_=="long");
    if(alignment_policy_!="baseline" && alignment_policy_!="hold" && alignment_policy_!="posterior" &&
       alignment_policy_!="split_hold" && alignment_policy_!="long") throw std::runtime_error("invalid alignment policy");
    covariance_policy_=declare_parameter("adapter.gnss_covariance_policy",std::string("legacy_latest"));
    if(covariance_policy_!="legacy_latest" && covariance_policy_!="legacy_trace" && covariance_policy_!="causal_report_history")
      throw std::runtime_error("invalid GNSS covariance policy");
    const auto quality_mode=declare_parameter("adapter.gnss_quality_mode",std::string("off"));
    if(quality_mode=="innovation") quality_.mode=rtk_quality::Mode::Innovation;
    else if(quality_mode=="recovery") quality_.mode=rtk_quality::Mode::Recovery;
    else if(quality_mode!="off") throw std::runtime_error("invalid GNSS quality mode");
    if(standalone_ && (quality_.mode!=rtk_quality::Mode::Off || alignment_policy_!="baseline"))throw std::runtime_error("standalone diagnostic supports baseline alignment and quality off only");
    const auto hold_clock_mode=declare_parameter("adapter.hold_clock_mode",std::string("legacy"));
    hold_clock_.configure(hold_clock_mode,declare_parameter("adapter.hold_tape_s",std::vector<double>{}));
    if(hold_clock_.mode!=hold_clock::Clock::Mode::Legacy && alignment_policy_!="hold")
      throw std::runtime_error("experimental hold clock requires hold alignment policy");
    if((hold_clock_.mode==hold_clock::Clock::Mode::RawEligible || hold_clock_.mode==hold_clock::Clock::Mode::RawEntryTrustedExit) && quality_.mode!=rtk_quality::Mode::Recovery)
      throw std::runtime_error("raw-eligible ablation expects recovery GNSS");
    if(hold_clock_.mode==hold_clock::Clock::Mode::DiagnosticTape && quality_.mode!=rtk_quality::Mode::Off)
      throw std::runtime_error("diagnostic tape ablation expects baseline GNSS");
    force_boundary_key_=declare_parameter("adapter.force_outage_boundary_keyframe",false);
    if(force_boundary_key_ && (alignment_policy_!="hold" || quality_.mode!=rtk_quality::Mode::Recovery ||
                              hold_clock_.mode!=hold_clock::Clock::Mode::Legacy))
      throw std::runtime_error("Run11-C boundary ablation expects legacy trusted recovery Hold");
    // C2 separate opt-in ablations; C3-B3 explicitly permits their combination.
    phase_shift_=declare_parameter("adapter.reference_phase_shift_s",0.);
    vertical_weight_enabled_=declare_parameter("adapter.vertical_weight_enabled",false);
    const bool allow_phase_vertical_combination=declare_parameter("adapter.allow_phase_vertical_combination",false);
    if(allow_phase_vertical_combination && !vertical_weight_enabled_)
      throw std::runtime_error("C3-B3 combination opt-in requires vertical weighting");
    if(!std::isfinite(phase_shift_) || std::abs(phase_shift_)>2.5 ||
       (phase_shift_!=0. && vertical_weight_enabled_ && !allow_phase_vertical_combination) ||
       ((phase_shift_!=0. || vertical_weight_enabled_) &&
         (hold_clock_.mode!=hold_clock::Clock::Mode::RawEntryTrustedExit || force_boundary_key_)))
      throw std::runtime_error("Run11-C2/B3 expects hybrid Hold ablations with explicit combination opt-in");
    c1_diagnostics_=declare_parameter("adapter.c1_diagnostics",false);
    c1_probe_=declare_parameter("adapter.c1_probe_rejected_entry",false);
    if(c1_probe_ && (!c1_diagnostics_ || !vertical_weight_enabled_ || phase_shift_!=0. ||
       hold_clock_.mode!=hold_clock::Clock::Mode::RawEntryTrustedExit || force_boundary_key_))
      throw std::runtime_error("C1 rejected-entry probe is diagnostic only");
    lio_huber_=declare_parameter("adapter.lio_huber",3.);
    gnss_huber_=declare_parameter("adapter.gnss_huber",3.);
    if(min_samples_<6||recovery_<1||min_span_<=0||max_dt_<=0||max_rmse_<=0)throw std::runtime_error("invalid adapter parameters");
    const auto dir=declare_parameter("adapter.output_dir",std::string("evidence"));
    std::filesystem::create_directories(dir); outdir_=dir;
    if(startup_gate_enabled_){
      startup_trace_.open(dir+"/startup_lio_gate.csv");
      startup_trace_<<std::setprecision(17)<<"event,observation_t,state_t,key_id,key_t,previous_key_id,previous_key_t,witness_t,pending\n";
      if(!startup_trace_)throw std::runtime_error("startup readiness trace open failed");
    }
    // Receipt is emitted by the actual C++ process after all policy validation.
    {
      const auto lim=rtk_quality::limits(compatibility_.quality);
      std::ofstream policy(dir+"/unified_policy_receipt.json");
      policy<<std::setprecision(17)
            <<"{\"profile\":\""<<compatibility_.name<<"\",\"rate_hz\":"<<compatibility_.rate_hz
            <<",\"continuity_s\":"<<compatibility_.continuity_s<<",\"hold_outage_s\":"<<hold_clock_.outage_s
            <<",\"healthy_state_s\":"<<compatibility_.healthy_state_s<<",\"healthy_report_s\":"<<compatibility_.healthy_report_s
            <<",\"gate_gap_s\":"<<lim.gap<<",\"gate_step_s\":"<<lim.step
            <<",\"recovery_samples\":"<<lim.samples<<",\"recovery_duration_s\":"<<lim.duration
            <<",\"factor_delay_s\":"<<factor_delay_<<"}\n";
      policy.flush();
      if(!policy)throw std::runtime_error("failed unified policy receipt");
    }
    {
      std::ofstream policy(dir+"/observation_policy_receipt.json");
      policy<<std::setprecision(17)<<"{\"continuity_distance_m\":"<<compatibility_.continuity_distance_m
            <<",\"valid_status_and_covariance\":"<<(compatibility_.evidence!=unified_fusion::FixEvidence::PrequalifiedFix?"true":"false")
            <<",\"strict_post_lock\":"<<(strict_cov_?"true":"false")
            <<",\"transport\":\""<<(compatibility_.transport==unified_fusion::Transport::LegacyBestEffort?"legacy_best_effort":"reliable_receipt")
            <<"\",\"factor_label\":\""<<compatibility_.factor_label<<"\",\"alignment\":\""<<alignment_policy_
            <<"\",\"precheck_fixes\":"<<recovery_<<",\"init_max_dt_s\":"<<max_dt_<<"}\n";
      policy.flush();if(!policy)throw std::runtime_error("failed observation policy receipt");
    }
    if(standalone_ || compatibility_.quality==rtk_quality::Profile::Recorded2Hz || synthetic){
      std::ofstream p(dir+"/extended_policy_receipt.json");
      p<<"{\"profile\":\""<<compatibility_.name<<"\",\"motion_heading_policy\":\""<<heading<<"\",\"quality_mode\":\""<<quality_mode<<"\",\"synthetic_only\":"<<(synthetic?"true":"false")<<",\"standalone_time_only_continuity\":"<<(standalone_?"true":"false")<<",\"formal_admission\":false}\n";
      if(!p)throw std::runtime_error("extended policy receipt failed");
    }
    if(standalone_){
      std::ofstream p(dir+"/standalone_factor_policy.json");
      p<<std::setprecision(17)<<"{\"rate_hz\":"<<compatibility_.rate_hz<<",\"sigma_cap_m\":"<<standalone_sigma_cap_<<",\"association_budget_s\":"<<unified_fusion::kAbsoluteAssociationBudgetS<<",\"formal_admission\":false}\n";
      if(!p)throw std::runtime_error("standalone factor policy receipt failed");
      standalone_factor_trace_.open(dir+"/standalone_factor_admission.csv");
      standalone_startup_trace_.open(dir+"/standalone_startup.csv");
      standalone_factor_trace_<<std::setprecision(17)<<"timestamp,sx,sy,sz,decision\n";
      standalone_startup_trace_<<std::setprecision(17)<<"timestamp,first_graph_state_t,delta_s\n";
      if(!standalone_factor_trace_||!standalone_startup_trace_)throw std::runtime_error("standalone admission receipt failed");
      heading_candidates_.open(dir+"/heading_candidates.csv");
      heading_candidates_<<std::setprecision(17)<<"timestamp,weighted,n,span,rmse,valid,yaw_sigma,effective_n,first_valid,first_yaw_sigma,second_valid,second_yaw_sigma,yaw_delta\n";
      if(!heading_candidates_)throw std::runtime_error("heading candidate trace failed");
    }
    lio_.open(dir+"/lio_local.tum"); local_.open(dir+"/hf_local.tum"); global_.open(dir+"/traj_online.txt");
    anchor_log_.open(dir+"/anchor_events.csv");
    anchor_log_<<std::setprecision(17)<<"timestamp,event,n,span,minor,major,rms,sigma,tgt_qx,tgt_qy,tgt_qz,tgt_qw\n";
    if(covariance_policy_!="legacy_latest"){
      covariance_trace_.open(dir+"/gnss_covariance_selection.csv");
      if(!covariance_trace_)throw std::runtime_error("covariance trace open failed");
      covariance_trace_<<std::setprecision(17)<<"timestamp,process_t,policy,legacy_state_t,legacy_report_t,legacy_used,causal_state_t,causal_report_t,causal_used,legacy_nis,causal_nis,legacy_state,legacy_reason,legacy_accept,causal_state,causal_reason,causal_accept,actual_state,actual_reason,actual_accept\n";
    }
    quality_log_.open(dir+"/gnss_quality.csv");
    quality_log_<<std::setprecision(17)<<"timestamp,state,reason,accepted,sigma_scale,residual_m,nis_proxy,cov_valid,cov_age_s,bridge_error_m,bridge_limit_m,relative_error_m,lio_age_s,sigma_x,sigma_y,sigma_z\n";
    if(!quality_log_) throw std::runtime_error("open GNSS quality log failed");
    vertical_log_.open(dir+"/gnss_vertical.csv");
    vertical_log_<<std::setprecision(17)<<"timestamp,state,reason,accepted,normal_trusted,model_valid,gnss_z,hf_pred_z,aligned_lio_z,residual_z_hf,residual_z_lio,alignment_state_t,alignment_report_t,process_t,lio_age,sigma_z_before,sigma_z_after,multiplier,sigma_x_before,sigma_y_before,sigma_x_after,sigma_y_after\n";
    if(!vertical_log_)throw std::runtime_error("open vertical diagnostic log failed");
    hold_log_.open(dir+"/hold_decisions.csv");
    hold_log_<<std::setprecision(17)<<"timestamp,hold,last_raw_fixed,last_raw_eligible,last_legacy_reliable,last_submitted,last_quality_trusted,force_keyframe_request\n";
    if(!hold_log_) throw std::runtime_error("open Hold diagnostic log failed");
    if(c1_diagnostics_){
      c1_pairs_.open(dir+"/c1_gnss_pairs.csv"); c1_cov_.open(dir+"/c1_reference_cov.csv");
      if(!c1_pairs_ || !c1_cov_)throw std::runtime_error("open C1 diagnostic outputs failed");
      c1_pairs_<<std::setprecision(17)<<"timestamp,process_t,lio_age,pair_valid,quality_accept,normal_trusted,submitted,probe,reason,lx,ly,lz,gx,gy,gz,hx,hy,hz,raw_sx,raw_sy,raw_sz,sx,sy,sz,first_hold_started\n";
      c1_cov_<<std::setprecision(17)<<"timestamp,report_timestamp";
      for(int i=0;i<6;++i)for(int j=0;j<6;++j)c1_cov_<<",c"<<i<<j;
      c1_cov_<<"\n";
    }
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
    rclcpp::QoS observation_qos(100);
    if(compatibility_.transport==unified_fusion::Transport::LegacyBestEffort) observation_qos.best_effort();
    else observation_qos.reliable();
    odom_sub_=create_subscription<Odom>("/lio/odom",observation_qos,[this](Odom::ConstSharedPtr m){
      double ts=stamp(m->header.stamp);if(ts<=last_lio_)return;last_lio_=ts;
      Pose T=pose(*m);write(lio_,ts,T); ++lio_count_;
      if(c1_diagnostics_ || reserve_fixes_ || quality_.mode==rtk_quality::Mode::Recovery){
        lio_history_.emplace_back(ts,T);
        while(lio_history_.size()>2 && ts-lio_history_.front().first>3.)lio_history_.pop_front();
        if(reserve_fixes_ || quality_.mode==rtk_quality::Mode::Recovery)matchReservedFixes();
      }
      if(!areRollAndPitchInited())return;
      if(!areYawAndPositionInited())initHeadingAndPositionAsIdentity();
      if(startup_gate_enabled_ && isGraphInited() && !startup_gate_.finished){
        pending_lio_.emplace_back(ts,T);++startup_enqueued_;
        traceStartup("enqueue",ts,-1.);
        if(pending_lio_.size()>200)throw std::runtime_error("startup LIO queue overflow");
        drainLio();
      }else if(factor_delay_>0. && isGraphInited()){
        pending_lio_.emplace_back(ts,T);
        if(pending_lio_.size()>200) throw std::runtime_error("LIO scheduling queue overflow");
        drainLio();
      }else submitLio(ts,T);
    });
    gnss_sub_=create_subscription<Fix>("/rtk/fixed",observation_qos,[this](Fix::ConstSharedPtr m){
      ++gnss_seen_;
      static std::ofstream receipt([this]() -> std::string {
        const char* dir=std::getenv("HF_E2CR2R2_TRACE_DIR");
        if (!dir && compatibility_.transport!=unified_fusion::Transport::LegacyBestEffort)
          throw std::runtime_error("missing R2R2 trace directory");
        return (dir?std::string(dir):outdir_)+"/gnss_received_ns.txt";
      }());
      if (!receipt) throw std::runtime_error("R2R2 receipt trace failed");
      receipt << (static_cast<std::int64_t>(m->header.stamp.sec)*1000000000LL
                  + m->header.stamp.nanosec) << '\n';

      if(compatibility_.evidence==unified_fusion::FixEvidence::ValidStatusAndCovariance){
        Eigen::Matrix3d C;
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=m->position_covariance[3*i+j];
        const auto verdict=unified_fusion::covarianceFix(m->status.status,m->latitude,m->longitude,m->altitude,
            m->position_covariance_type!=Fix::COVARIANCE_TYPE_UNKNOWN,C,locked_,strict_cov_);
        if(verdict!=unified_fusion::FixAdmission::Accept){
          ++gnss_rejected_;if(verdict==unified_fusion::FixAdmission::StrictPostLock)++strict_rejected_;return;
        }
      }else if(standalone_){
        Eigen::Matrix3d C;for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=m->position_covariance[3*i+j];
        if(unified_fusion::standaloneFix(m->status.status,m->latitude,m->longitude,m->altitude,m->position_covariance_type!=Fix::COVARIANCE_TYPE_UNKNOWN,C)!=unified_fusion::FixAdmission::Accept){++gnss_rejected_;return;}
      }else if(!std::isfinite(m->latitude)||!std::isfinite(m->longitude)||!std::isfinite(m->altitude)){
        ++gnss_rejected_;return;
      }
      double ts=stamp(m->header.stamp);if(ts<=last_fix_){++gnss_nonmonotonic_;return;}
      V3 enu=geo_.enu(*m);
      bool continuous=ts-last_fix_<=compatibility_.continuity_s && (standalone_ || (enu-last_enu_).norm()<compatibility_.continuity_distance_m);
      consecutive_=continuous?consecutive_+1:1;last_fix_=ts;last_enu_=enu;
      if(consecutive_<recovery_){++gnss_waiting_;return;}++gnss_admitted_;
      last_raw_eligible_fix_=ts;
      if(!locked_ || quality_.mode==rtk_quality::Mode::Off) last_reliable_fix_=ts;
      pending_.push_back({ts,enu,*m}); if(pending_.size()>100){++gnss_queue_drop_;pending_.pop_front();}
      processFixes();
    });
    global_pub_=create_publisher<Odom>("/rtk/fused_enu",10);
  }
  ~Estimator() override {
    std::ofstream s(outdir_+"/adapter_summary.json");
    s<<"{\"lio_received\":"<<lio_count_<<",\"lio_submitted\":"<<lio_submitted_<<",\"gnss_submitted\":"<<gnss_submitted_<<",\"global_samples\":"<<global_count_<<",\"heading_locked\":"<<(locked_?"true":"false")
     <<",\"gnss_seen\":"<<gnss_seen_<<",\"gnss_rejected\":"<<gnss_rejected_
     <<",\"gnss_waiting\":"<<gnss_waiting_<<",\"gnss_admitted\":"<<gnss_admitted_
     <<",\"gnss_matched\":"<<gnss_matched_<<",\"strict_rejected\":"<<strict_rejected_
     <<",\"gnss_nonmonotonic\":"<<gnss_nonmonotonic_<<",\"gnss_queue_drop\":"<<gnss_queue_drop_
     <<",\"gnss_pending_at_shutdown\":"<<pending_.size()<<",\"lio_pending_at_shutdown\":"<<pending_lio_.size();
    if(startup_gate_enabled_)s<<",\"startup_lio_enqueued\":"<<startup_enqueued_
                     <<",\"startup_lio_released\":"<<startup_released_
                     <<",\"startup_lio_finished\":"<<(startup_gate_.finished?"true":"false");
    if(standalone_)s<<std::setprecision(17)<<",\"standalone_first_graph_state_t\":"<<standalone_first_graph_state_t_
                     <<",\"standalone_lio_pregraph_rejected\":"<<standalone_lio_pregraph_rejected_
                     <<",\"standalone_factor_candidates\":"<<standalone_factor_candidates_
                     <<",\"standalone_sigma_rejected\":"<<standalone_sigma_rejected_;
    s<<"}\n";
  }
 protected:
  void publishState(const std::shared_ptr<SafeIntegratedNavState>& st,
                    const std::shared_ptr<SafeNavStateWithCovarianceAndBias>& opt) override {
    if(!isGraphInited())return;
    double ts=st->getTimeK();Pose T=st->getT_W_Ik();
    if(!T.matrix().allFinite())throw std::runtime_error("nonfinite HF pose");
    if(!history_.empty()&&ts<=history_.back().first)return;
    if(standalone_&&standalone_first_graph_state_t_<0.)standalone_first_graph_state_t_=ts;
    history_.push_back({ts,T});
    while(history_.size()>2 && ts-history_.front().first>3.)history_.pop_front();
    // Single rclcpp::spin executor: sample graph key after IMU state creation.
    if(startup_gate_enabled_&&!startup_gate_.finished)
      startup_gate_.observe(graphMgrPtr_->getPropagatedStateKey(),ts);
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
    quality_cov_=opt->getPoseCovariance(); quality_cov_time_=t; quality_cov_report_t_=report_t;
    if(covariance_policy_!="legacy_latest" && quality_cov_.allFinite())
      covariance_history_.push(t,report_t,quality_cov_);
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
      // Capture a causal reference from the last healthy epoch, not from the outage.
      if(locked_ && last_reliable_fix_>=0 && t<=last_reliable_fix_+compatibility_.healthy_state_s && report_t-last_reliable_fix_<=compatibility_.healthy_report_s){
        last_healthy_rotation_=a->second.linear();healthy_rotation_valid_=true;
      }
      if(a->second.matrix().allFinite()){
        latest_alignment_.matrix()=a->second.matrix();latest_alignment_t_=t;latest_alignment_report_t_=report_t;
      }
      Eigen::Quaterniond q(a->second.linear());
      alignment_<<t<<","<<report_t;
      csvVector(alignment_,a->second.translation()); csvVector(alignment_,q.coeffs());
      const auto& cov=opt->getReferenceFrameTransformsCovariance().getTransformsMap();
      const auto c=cov.find(pair);
      if(c!=cov.end()){
        csvVector(alignment_,c->second.diagonal());
        if(c1_diagnostics_){
          c1_cov_<<t<<","<<report_t;
          for(int i=0;i<6;++i)for(int j=0;j<6;++j)c1_cov_<<","<<c->second(i,j);
          c1_cov_<<"\n";
        }
      }
      else for(int i=0;i<6;++i)alignment_<<",nan";
      alignment_<<"\n";
    }
  }
  void submitLio(double t,const Pose& T){
    if(standalone_&&isGraphInited()&&unified_fusion::standaloneBeforeGraphSupport(t,standalone_first_graph_state_t_)){
      ++standalone_lio_pregraph_rejected_;
      standalone_startup_trace_<<t<<","<<standalone_first_graph_state_t_<<","<<standalone_first_graph_state_t_-t<<"\n";standalone_startup_trace_.flush();
      return;
    }
    // Delayed pre-lock measurements must keep the startup model.
    const V6& effective_walk=(locked_ && t>heading_lock_t_) ? post_lock_walk_ : walk_;
    UnaryMeasurementXDAbsolute<Pose,6> obs("LioAbsolute",10,"imu","imu_corrected",
      RobustNorm::Huber(lio_huber_),t,10.,T,pose_sigma_,"lio_world","hf_world",align_sigma_,effective_walk);
    unified_fusion::setReferenceOptions(obs,gravity_aligned_walk_,phase_shift_,false);
    if(alignment_policy_!="baseline" && locked_ && last_reliable_fix_>0){
      const bool outage=hold_clock_.outage(t,last_reliable_fix_,last_raw_eligible_fix_,in_outage_);
      // One LIO measurement at the rising Hold edge. No new GNSS factor, no prior.
      // Graph-level logging verifies that the request actually creates a key.
      const bool boundary=force_boundary_key_ && outage && !in_outage_;
      unified_fusion::setReferenceOptions(obs,gravity_aligned_walk_,phase_shift_,boundary);
      hold_log_<<t<<","<<int(outage)<<","<<last_fix_<<","<<last_raw_eligible_fix_<<","<<last_reliable_fix_
               <<","<<last_submitted_fix_<<","<<last_quality_trusted_fix_<<","<<int(boundary)<<"\n";
      obs.holdReferenceKeyframe=outage;
      if(outage && !in_outage_){
        c1_first_hold_started_=true;
        AlignmentFit f;
        if(alignment_policy_=="long")f=longFit(anchor_pairs_,last_reliable_fix_,anchor_window_);
        if(f.valid){obs.referenceTiltTarget=f.rotation;obs.referenceTiltSigma=f.sigma;}
        else if(alignment_policy_=="posterior" && healthy_rotation_valid_){
          obs.referenceTiltTarget=last_healthy_rotation_;obs.referenceTiltSigma=.005;
        }
        Eigen::Quaterniond q(obs.referenceTiltTarget.value_or(Eigen::Matrix3d::Identity()));
        anchor_log_<<t<<","<<(obs.referenceTiltTarget?"anchor_requested":"hold_only")<<","<<f.n<<","<<f.span<<","<<f.minor<<","<<f.major<<","<<f.rms<<","<<obs.referenceTiltSigma<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"\n";
        anchor_log_.flush();
      }else if(!outage && in_outage_){
        anchor_log_<<t<<",recovered,0,0,0,0,0,0,0,0,0,1\n";anchor_log_.flush();
      }
      in_outage_=outage;
    }
    addUnaryPose3AbsoluteMeasurement(obs);
    if(isGraphInited())++lio_submitted_;
  }
  void traceStartup(const char* event,double t,double witness){
    startup_trace_<<event<<","<<t<<","<<startup_gate_.state_t<<","<<startup_gate_.key<<","
                  <<startup_gate_.key_t<<","<<startup_gate_.previous_key<<","<<startup_gate_.previous_t
                  <<","<<witness<<","<<pending_lio_.size()<<"\n";
    startup_trace_.flush();if(!startup_trace_)throw std::runtime_error("startup readiness trace failed");
  }
  void drainLio(){
    if(startup_gate_enabled_&&!startup_gate_.finished){
      while(!pending_lio_.empty()){
        const auto& a=pending_lio_.front();
        const double w=startup_gate_.witness(a.first);
        if(w<0.){
          if(startup_gate_.overdue(a.first))throw std::runtime_error("startup LIO graph readiness deadline; no silent drop");
          return;
        }
        auto value=a;pending_lio_.pop_front();
        traceStartup("release",value.first,w);
        submitLio(value.first,value.second);++startup_released_;
      }
      if(startup_enqueued_>0)startup_gate_.finished=true;
      return;
    }
    while(!pending_lio_.empty()&&!history_.empty()&&pending_lio_.front().first+factor_delay_<=history_.back().first){
      auto a=pending_lio_.front();pending_lio_.pop_front();submitLio(a.first,a.second);
    }
  }
  // Use only raw Super-LIO samples available by this callback. If the
  // bracket is incomplete, a <=200ms preceding observation is allowed.
  bool lioAntennaAt(double t,V3& point,double& age) const {
    auto hi=std::upper_bound(lio_history_.begin(),lio_history_.end(),t,
                            [](double t,const auto& p){return t<p.first;});
    if(hi==lio_history_.begin())return false;
    auto lo=std::prev(hi);age=t-lo->first;
    if(age>.20 || age<0.)return false;
    point=lo->second*antenna_;
    if(hi!=lio_history_.end() && hi->first-t<=.20){
      double u=(t-lo->first)/(hi->first-lo->first);
      point=(1-u)*point+u*(hi->second*antenna_);
    }
    return true;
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
      V3 w=P*antenna_; ++gnss_matched_;
      if(!locked_){
        const double var=standalone_?.5*(g.msg.position_covariance[0]+g.msg.position_covariance[4]):1.;
        pairs_.push_back({g.t,w,g.e,var});
        while(pairs_.size()>2&&g.t-pairs_.front().t>60.)pairs_.pop_front();
        if(pairs_.size()<static_cast<size_t>(min_samples_))continue;
        auto fitter=weighted_heading_?weightedFit:fit;auto f=fitter(pairs_,0,pairs_.size());auto f1=fitter(pairs_,0,pairs_.size()/2);auto f2=fitter(pairs_,pairs_.size()/2,pairs_.size());
        if(standalone_){heading_candidates_<<g.t<<","<<int(weighted_heading_)<<","<<pairs_.size()<<","<<f.span<<","<<f.rmse<<","<<int(f.valid)<<","<<f.yaw_sigma<<","<<f.effective_n<<","<<int(f1.valid)<<","<<f1.yaw_sigma<<","<<int(f2.valid)<<","<<f2.yaw_sigma<<","<<std::abs(std::remainder(f1.yaw-f2.yaw,2*pi))<<"\n";heading_candidates_.flush();}
        if(!f.valid||!f1.valid||!f2.valid||f.span<min_span_||f.rmse>max_rmse_||std::abs(std::remainder(f1.yaw-f2.yaw,2*pi))>max_yaw_delta_)continue;
        E_W_.linear()=Eigen::AngleAxisd(f.yaw,V3::UnitZ()).toRotationMatrix(); E_W_.translation()=f.trans; heading_lock_t_=g.t; locked_=true;
        std::ofstream o(outdir_+"/enu_origin.json");o<<std::setprecision(15)<<"["<<geo_.origin.x()<<","<<geo_.origin.y()<<","<<geo_.origin.z()<<"]\n";
        std::ofstream tf(outdir_+"/heading_alignment.txt");tf<<std::setprecision(15)<<g.t<<" "<<f.yaw<<" "<<f.rmse<<" "<<f.span<<"\n"<<E_W_.matrix()<<"\n";
        if(quality_.mode!=rtk_quality::Mode::Off){
          V3 lo=V3::Zero();double age=-1.;
          if(quality_.mode!=rtk_quality::Mode::Recovery || lioAntennaAt(g.t,lo,age)){
            quality_.seed(g.t,E_W_.inverse()*g.e,lo);
            last_quality_trusted_fix_=g.t;
          }
        }
        diag_<<g.t<<",heading_locked,"<<f.yaw<<"\n";diag_.flush();
        RCLCPP_INFO(get_logger(),"Motion heading locked: yaw %.3f rad span %.2f rmse %.3f",f.yaw,f.span,f.rmse);
        continue;
      }
      // Reserve at most 2 Hz after motion-heading lock. Do not also add these fixes
      // as HF GNSS factors. The split_hold control uses exactly the same partition.
      if(reserve_fixes_ && g.t-last_reserved_fix_>=.499){
        last_reserved_fix_=g.t;reserved_.emplace_back(g.t,E_W_.inverse()*g.e);
        matchReservedFixes();continue;
      }
      V3 sigma=fallback_;
      Eigen::Matrix3d C;for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=g.msg.position_covariance[3*i+j];
      if(g.msg.position_covariance_type!=Fix::COVARIANCE_TYPE_UNKNOWN && C.allFinite() && C.diagonal().minCoeff()>0){
        C=(C+C.transpose()).eval()*.5;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
        if(es.eigenvalues().minCoeff()>0) {C.diagonal()=C.diagonal().cwiseMax(min_sigma_.cwiseProduct(min_sigma_));C=E_W_.linear().transpose()*C*E_W_.linear();sigma=C.diagonal().cwiseMax(0.).cwiseSqrt();}
      }
      V3 z=E_W_.inverse()*g.e;
      const V3 raw_sigma=sigma;
      auto c1_log=[&](const V3& lo,double age,bool valid,bool accept,bool normal,bool submitted,bool probe,const std::string& reason){
        if(!c1_diagnostics_)return;
        c1_pairs_<<g.t<<","<<history_.back().first<<","<<age<<","<<int(valid)<<","<<int(accept)<<","<<int(normal)<<","<<int(submitted)<<","<<int(probe)<<","<<reason;
        csvVector(c1_pairs_,lo);csvVector(c1_pairs_,z);csvVector(c1_pairs_,w);
        csvVector(c1_pairs_,raw_sigma);csvVector(c1_pairs_,sigma);
        c1_pairs_<<","<<int(c1_first_hold_started_)<<"\n";c1_pairs_.flush();
      };
      if(standalone_){
        ++standalone_factor_candidates_;
        const bool valid=unified_fusion::standaloneFactorSigmaAccepted(sigma.x(),sigma.y(),sigma.z(),standalone_sigma_cap_);
        standalone_factor_trace_<<g.t;csvVector(standalone_factor_trace_,sigma);
        standalone_factor_trace_<<","<<(valid?"submit":"sigma_rejected")<<"\n";standalone_factor_trace_.flush();
        if(!valid){
          ++standalone_sigma_rejected_;
          if(c1_diagnostics_){V3 lo=V3::Zero();double age=-1.;const bool paired=lioAntennaAt(g.t,lo,age);c1_log(lo,age,paired,false,false,false,false,"standalone_sigma_cap");}
          continue;
        }
      }
      if(quality_.mode!=rtk_quality::Mode::Off){
        V3 lo=V3::Zero();double lio_age=-1.;
        if(quality_.mode==rtk_quality::Mode::Recovery && !lioAntennaAt(g.t,lo,lio_age)){
          quality_log_<<g.t<<",degraded,lio_unavailable,0,1,"<<(z-w).norm()<<",-1,0,-1,0,0,0,"<<lio_age<<",0,0,0\n";
          c1_log(lo,lio_age,false,false,false,false,false,"lio_unavailable");
          continue;
        }
        double age=g.t-quality_cov_time_;
        const bool valid=quality_cov_time_>0. && age>=0. && age<=2. && quality_cov_.allFinite();
        const double gap=quality_.last>0.?std::max(0.,g.t-quality_.last):0.;
        bool cov_used=false;
        Eigen::Matrix3d S=rtk_quality::predictionCov(quality_cov_,valid,w,valid?age:1.,gap,&cov_used);
        S.diagonal()+=sigma.cwiseProduct(sigma);
        // The two policies are evaluated on a copy of the same incoming Gate
        // state. Shadow decisions are diagnostic only; exactly one mutates Gate.
        if(covariance_policy_!="legacy_latest"){
          const auto* c=covariance_history_.select(g.t);
          const double causal_age=c?g.t-c->state_t:-1.;
          bool causal_used=false;
          rtk_quality::M6 causal_cov=rtk_quality::M6::Zero();
          if(c)causal_cov=c->cov;
          Eigen::Matrix3d C=rtk_quality::predictionCov(causal_cov,c!=nullptr,w,c?causal_age:1.,gap,&causal_used);
          C.diagonal()+=sigma.cwiseProduct(sigma);
          auto legacy_shadow=quality_,causal_shadow=quality_;
          const auto l=legacy_shadow.evaluate(g.t,z,w,lo,S);
          const auto h=causal_shadow.evaluate(g.t,z,w,lo,C);
          const bool use_history=covariance_policy_=="causal_report_history";
          const auto& a=use_history?h:l;
          covariance_trace_<<g.t<<","<<history_.back().first<<","<<covariance_policy_<<","<<quality_cov_time_<<","<<quality_cov_report_t_<<","<<int(cov_used)
              <<","<<(c?c->state_t:-1.)<<","<<(c?c->report_t:-1.)<<","<<int(causal_used)
              <<","<<l.nis<<","<<h.nis<<","<<l.state<<","<<l.reason<<","<<int(l.accept)<<","<<h.state<<","<<h.reason<<","<<int(h.accept)
              <<","<<a.state<<","<<a.reason<<","<<int(a.accept)<<"\n";
          covariance_trace_.flush();
          if(use_history){S=C;age=causal_age;cov_used=causal_used;}
        }
        const auto q=quality_.evaluate(g.t,z,w,lo,S);
        sigma=rtk_quality::effectiveSigma(sigma,q,(z-w).norm());
        // No accepted/rejected set or Hold clock is modified directly here.
        // Use only the last reported decentered alignment and causal LIO antenna.
        const bool normal_trusted=q.accept && quality_.trusted && std::string(q.reason)=="innovation_pass";
        const bool model_valid=quality_.mode==rtk_quality::Mode::Recovery &&
           vertical_weight::validModel(g.t,latest_alignment_t_,latest_alignment_report_t_,history_.back().first,lio_age);
        const double aligned_lio_z=model_valid?(latest_alignment_*lo).z():0.;
        const double residual_z_lio=model_valid?z.z()-aligned_lio_z:0.;
        const V3 sigma_before=sigma;
        const double multiplier=vertical_weight::sigmaMultiplier(vertical_weight_enabled_,normal_trusted,model_valid,residual_z_lio,sigma.z());
        sigma.z()*=multiplier;
        vertical_log_<<g.t<<","<<q.state<<","<<q.reason<<","<<int(q.accept)<<","<<int(normal_trusted)<<","
                     <<int(model_valid)<<","<<z.z()<<","<<w.z()<<","<<aligned_lio_z<<","<<z.z()-w.z()<<","
                     <<residual_z_lio<<","<<latest_alignment_t_<<","<<latest_alignment_report_t_<<","<<history_.back().first<<","
                     <<lio_age<<","<<sigma_before.z()<<","<<sigma.z()<<","<<multiplier<<","
                     <<sigma_before.x()<<","<<sigma_before.y()<<","<<sigma.x()<<","<<sigma.y()<<"\n";
        vertical_log_.flush();
        quality_log_<<g.t<<","<<q.state<<","<<q.reason<<","<<int(q.accept)<<","<<q.scale<<","<<(z-w).norm()<<","
                     <<q.nis<<","<<int(cov_used)<<","<<age<<","<<q.bridge_error<<","<<q.bridge_limit<<","<<q.relative_error<<","<<lio_age<<","<<sigma.x()<<","<<sigma.y()<<","<<sigma.z()<<"\n";
        quality_log_.flush();
        // Offline experimental counterfactual: submit only rejected recovery-window fixes before
        // first Hold, at their original raw sigma. Do not mark trusted or change Hold clocks.
        const bool probe=c1_probe_ && !c1_first_hold_started_ && !q.accept && std::string(q.reason)=="recovery_window";
        if(probe)sigma=raw_sigma;
        c1_log(lo,lio_age,true,q.accept,normal_trusted,q.accept || probe,probe,q.reason);
        if(!q.accept && !probe)continue;
        if(q.accept && (quality_.trusted || quality_.mode==rtk_quality::Mode::Innovation)){
          last_reliable_fix_=g.t;last_quality_trusted_fix_=g.t;
        }
      }else if(c1_diagnostics_){
        V3 lo=V3::Zero();double age=-1.;const bool valid=lioAntennaAt(g.t,lo,age);
        c1_log(lo,age,valid,true,false,true,false,"raw");
      }
      UnaryMeasurementXDAbsolute<V3,3> obs(std::string(compatibility_.factor_label),static_cast<int>(compatibility_.rate_hz),"gnss_antenna","gnss_antenna_corrected",RobustNorm::Huber(gnss_huber_),g.t,standalone_?standalone_sigma_cap_:10.,z,sigma,"hf_world","hf_world");
      addUnaryPosition3AbsoluteMeasurement(obs);++gnss_submitted_;
      last_submitted_fix_=g.t;
      diag_<<std::setprecision(15)<<g.t<<",gnss_submitted,"<<(z-w).norm()<<"\n";diag_.flush();
    }
  }
  void matchReservedFixes(){
    while(!reserved_.empty() && lio_history_.size()>1 && reserved_.front().first<=lio_history_.back().first){
      auto a=reserved_.front();reserved_.pop_front();
      auto hi=std::lower_bound(lio_history_.begin(),lio_history_.end(),a.first,[](const auto& b,double t){return b.first<t;});
      if(hi==lio_history_.begin()||hi==lio_history_.end())continue;
      auto lo=std::prev(hi);if(a.first-lo->first>.15||hi->first-a.first>.15)continue;
      double u=(a.first-lo->first)/(hi->first-lo->first);
      V3 m=(1-u)*(lo->second*antenna_)+u*(hi->second*antenna_);
      anchor_pairs_.push_back({a.first,m,a.second});
      while(anchor_pairs_.size()>2 && a.first-anchor_pairs_.front().t>120.)anchor_pairs_.pop_front();
    }
  }
  struct Pending{double t;V3 e;Fix msg;};
  std::deque<std::pair<double,Pose>> lio_history_;
  std::deque<std::pair<double,V3>> reserved_;
  std::deque<AlignmentPair> anchor_pairs_;
  rtk_quality::Gate quality_;
  rtk_quality::M6 quality_cov_=rtk_quality::M6::Zero();double quality_cov_time_=-1.,quality_cov_report_t_=-1.;
  std::string covariance_policy_="legacy_latest";
  unified_fusion::CausalCovarianceHistory<rtk_quality::M6> covariance_history_;
  std::ofstream covariance_trace_;
  std::ofstream quality_log_,hold_log_,vertical_log_,c1_pairs_,c1_cov_;
  bool c1_diagnostics_=false,c1_probe_=false,c1_first_hold_started_=false;
  Pose latest_alignment_=Pose::Identity();
  double latest_alignment_t_=-1.,latest_alignment_report_t_=-1.,phase_shift_=0.;
  bool vertical_weight_enabled_=false;
  hold_clock::Clock hold_clock_;
  double last_raw_eligible_fix_=-1.,last_submitted_fix_=-1.,last_quality_trusted_fix_=-1.;
  std::ofstream heading_candidates_;
  std::ofstream anchor_log_;std::string alignment_policy_;
  bool gravity_aligned_walk_=false;
  double anchor_window_=60.,last_reliable_fix_=-1.,last_reserved_fix_=-1.;
  Eigen::Matrix3d last_healthy_rotation_=Eigen::Matrix3d::Identity();
  bool reserve_fixes_=false,healthy_rotation_valid_=false,in_outage_=false,force_boundary_key_=false;
  unified_fusion::StartupLioGate startup_gate_;
  bool startup_gate_enabled_=false;
  size_t startup_enqueued_=0,startup_released_=0;
  std::ofstream startup_trace_;
  std::deque<std::pair<double,Pose>> pending_lio_;
  std::deque<Pending> pending_;std::deque<std::pair<double,Pose>> history_;std::deque<Pair> pairs_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;rclcpp::Subscription<Fix>::SharedPtr gnss_sub_;
  rclcpp::Publisher<Odom>::SharedPtr global_pub_;
  std::ofstream lio_,local_,global_,diag_,optimized_,odom_,world_odom_,states_,alignment_;std::string outdir_;Geo geo_;Pose E_W_=Pose::Identity();
  V3 antenna_,base_,min_sigma_,fallback_,last_enu_=V3::Zero();V6 pose_sigma_,align_sigma_,walk_,post_lock_walk_;
  double heading_lock_t_=-1.;
  double last_lio_=-1,last_fix_=-1,last_export_=-1,min_span_,max_rmse_,max_yaw_delta_,max_dt_,lio_huber_,gnss_huber_;
  unified_fusion::CompatibilityProfile compatibility_{};
  bool strict_cov_=false,standalone_=false,weighted_heading_=false;
  double standalone_first_graph_state_t_=-1.,standalone_sigma_cap_=unified_fusion::kStandaloneDefaultSigmaCapM;
  size_t standalone_lio_pregraph_rejected_=0,standalone_factor_candidates_=0,standalone_sigma_rejected_=0;
  std::ofstream standalone_factor_trace_,standalone_startup_trace_;
  size_t gnss_seen_=0,gnss_rejected_=0,gnss_waiting_=0,gnss_admitted_=0,gnss_matched_=0,strict_rejected_=0;
  size_t gnss_nonmonotonic_=0,gnss_queue_drop_=0;
  double last_opt_=-1.,factor_delay_=0.;
  int min_samples_,recovery_,consecutive_=0;bool locked_=false;size_t lio_count_=0,lio_submitted_=0,gnss_submitted_=0,global_count_=0;
};
int main(int argc,char**argv){
if(argc==2 && std::string(argv[1])=="--self-test"){
  std::deque<Pair> p; double yaw=.7; Eigen::Matrix3d R=Eigen::AngleAxisd(yaw,V3::UnitZ()).toRotationMatrix();V3 t(10,20,3);
  for(int i=0;i<20;i++){V3 w(i*.4,std::sin(i*.2),i*.01);p.push_back({double(i),w,R*w+t});}
  Fit f=fit(p,0,p.size());if(!f.valid||std::abs(f.yaw-yaw)>1e-9||(f.trans-t).norm()>1e-9||f.rmse>1e-9)return 1;
  std::deque<AlignmentPair> ap;
  const Eigen::Matrix3d ar=(Eigen::AngleAxisd(.3,V3::UnitZ())*Eigen::AngleAxisd(.025,V3::UnitY())).toRotationMatrix();
  for(int i=0;i<80;++i){V3 x(i*.5,8.*std::sin(i*.08),.1*std::sin(i*.2));ap.push_back({double(i),x,ar*x+V3(3.,2.,1.)});}
  auto af=longFit(ap,79.,120.);if(!af.valid||(af.rotation-ar).norm()>1e-8)return 2;
  for(auto& a:ap){a.m.y()=0.;a.w=ar*a.m+V3(3.,2.,1.);}
  if(longFit(ap,79.,120.).valid)return 3;
  if(!rtk_quality::selfTest())return 4;
  if(!hold_clock::selfTest())return 5;
  if(!vertical_weight::selfTest())return 6;
  std::cout<<"motion heading, long-baseline, GNSS quality, Hold and vertical-weight synthetic tests passed"<<std::endl;return 0;
}
rclcpp::init(argc,argv);try{auto n=std::make_shared<Estimator>();n->start();rclcpp::spin(n);n.reset();}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
