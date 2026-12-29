"""Reversible candidate-only delta on exact B3-M source and header receipt."""
import difflib,hashlib,json,shutil,sys
from pathlib import Path
H=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main(source,receipt,parent,evidence):
    source,receipt,parent,evidence=map(Path,(source,receipt,parent,evidence))
    r=json.loads(receipt.read_text());p=json.loads(parent.read_text());assert r==p
    assert sha(source)==p['source_files']['src/estimator.cpp']=='d9d0bfea165e04ae6a902d6c42c66035a450185084ecc22e0fd6df154d10f606'
    for k,v in p['source_files'].items():assert sha(source.parent.parent/k)==v,k
    original=source.read_text();s=original
    edits=[
      ('#include "recorded_anchor.h"','#include "recorded_anchor.h"\n#include "joint_anchor_gnss.h"'),
      ('''    if((fixture&&map_recorded_)||source_flags_.map!=(fixture||map_recorded_)||(source_flags_.map&&source_flags_.gnss))
      throw std::invalid_argument("Map-1-C2 requires one explicit map mode and GNSS disabled");
    if(map_recorded_){''','''    joint_mode_=unified_fusion::map1c3b::select(
      declare_parameter("adapter.joint_map_enu_mode",std::string("off"),source_flag_descriptor),
      source_flags_.gnss,source_flags_.map,fixture,map_recorded_);
    if(jointActive()){
      unified_fusion::map1c3b::verifyReceipt(
        declare_parameter("adapter.joint_georef_sha256",std::string(""),source_flag_descriptor),
        declare_parameter("adapter.joint_gnss_tape_sha256",std::string(""),source_flag_descriptor));
    }
    if(map_recorded_||jointActive()){'''),
      ('    const auto dir=declare_parameter("adapter.output_dir",std::string("evidence"));','''    if(jointActive()&&(compatibility_.name!="native_10hz"||recovery_!=unified_fusion::map1c3b::recovery||
        std::abs(factor_delay_-unified_fusion::map1c3b::delay)>1e-12||std::abs(max_dt_-.02)>1e-12||
        quality_.mode!=rtk_quality::Mode::Off||alignment_policy_!="baseline"||gnss_huber_!=3.||
        (antenna_-unified_fusion::map1c3b::antenna()).norm()>1e-12||!antenna_.allFinite()||
        (base_-unified_fusion::map1c3b::base()).norm()>1e-12||!base_.allFinite()))
      throw std::invalid_argument("C3 incompatible frozen source/lever/timing/quality policy");
    const auto dir=declare_parameter("adapter.output_dir",std::string("evidence"));'''),
      ('''      if(map_recorded_){
        map_anchor_trace_.open(dir+"/map_prior_anchor.csv");
        map_anchor_trace_<<std::setprecision(17)<<"event,source_ns,state_s,lo_s,hi_s,tx,ty,tz,qx,qy,qz,qw\\n";
        map_callback_trace_.open''','''      if(map_recorded_){
        map_callback_trace_.open'''),
      ('''        if(!map_anchor_trace_||!map_callback_trace_||!map_innovation_trace_)throw std::runtime_error("map prior trace open failed");''','''        if(!map_callback_trace_||!map_innovation_trace_)throw std::runtime_error("map prior trace open failed");'''),
      ('    // Receipt is emitted by the actual C++ process', '''    if(map_recorded_||jointActive()){
      map_anchor_trace_.open(dir+"/map_prior_anchor.csv");
      map_anchor_trace_<<std::setprecision(17)<<"event,source_ns,state_s,lo_s,hi_s,tx,ty,tz,qx,qy,qz,qw\\n";
      if(!map_anchor_trace_)throw std::runtime_error("map prior anchor trace open failed");
    }
    if(jointActive()){
      joint_trace_.open(dir+"/joint_gnss_lifecycle.csv");
      joint_trace_<<std::setprecision(17)<<"event,source_ns,state_s,graph_key_witness_s,pending,zx,zy,zz,px,py,pz,sx,sy,sz\\n";
      if(!joint_trace_)throw std::runtime_error("joint GNSS trace open failed");
    }
    // Receipt is emitted by the actual C++ process'''),
      ('    if(map_recorded_)map_anchor_sub_=create_subscription<Odom>','    if(map_recorded_||jointActive())map_anchor_sub_=create_subscription<Odom>'),
      ('''                  + m->header.stamp.nanosec) << '\\n';

      if(compatibility_.evidence''','''                  + m->header.stamp.nanosec) << '\\n';
      if(jointActive()){
        receipt.flush();if(!receipt)throw std::runtime_error("C3 GNSS callback receipt failed");
        receiveJointFix(*m);return;
      }

      if(compatibility_.evidence'''),
      ('''    if(outdir_.empty())return;
    std::ofstream s''','''    if(outdir_.empty())return;
    if(jointActive()){
      // Never manufacture a terminal graph state: every queued fix has an explicit terminal outcome.
      try{
        while(joint_queue_.size()){
          const auto a=joint_queue_.pop();++gnss_rejected_;++joint_terminal_rejected_;++joint_process_rejected_;
          jointLog(map_binding_.enu()?"terminal_pending":"terminal_unbound",a.ns);
        }
      }catch(const std::exception&){joint_shutdown_trace_ok_=false;}
    }
    std::ofstream s'''),
      ('''    if(source_flags_.map)s<<",\\"map_seen\\":"''','''    if(jointActive())s<<",\\"joint_bound\\":"<<(map_binding_.enu()?"true":"false")
      <<",\\"joint_bind_count\\":"<<joint_bind_count_<<",\\"joint_input_rejected\\":"<<joint_input_rejected_
      <<",\\"joint_process_rejected\\":"<<joint_process_rejected_<<",\\"joint_terminal_rejected\\":"<<joint_terminal_rejected_
      <<",\\"joint_pending_at_shutdown\\":"<<joint_queue_.size()<<",\\"joint_shutdown_trace_ok\\":"<<(joint_shutdown_trace_ok_?"true":"false");
    if(source_flags_.map)s<<",\\"map_seen\\":"'''),
      ('''    processFixes();
    if(source_flags_.map){
      const auto k=graphMgrPtr_->getPropagatedStateKey();''','''    if(!jointActive())processFixes();
    if(source_flags_.map||jointActive()){
      const auto k=graphMgrPtr_->getPropagatedStateKey();'''),
      ('''      if(map_recorded_)advancePriorAnchor();
      drainMap();''','''      if(map_recorded_||jointActive())advancePriorAnchor();
      if(source_flags_.map)drainMap();
      if(jointActive())drainJoint();'''),
      ('    if(source_flags_.gnss&&locked_){','    if(source_flags_.gnss&&(locked_||(jointActive()&&map_binding_.enu()))){'),
      ('''    if(prior_anchor_.bind(history_.back().first,map_binding_))
      anchorTrace("bound",unified_fusion::map1c2m::boot_ns,map_binding_.map()->T_FW);''','''    if(prior_anchor_.bind(history_.back().first,map_binding_)){
      anchorTrace("bound",unified_fusion::map1c2m::boot_ns,map_binding_.map()->T_FW);
      if(jointActive()){
        unified_fusion::map1c3b::deriveOnce(map_binding_);
        E_W_=map_binding_.enu()->T_FW;++joint_bind_count_;
        std::ofstream o(outdir_+"/enu_origin.json");
        const auto lla=unified_fusion::map1c3b::origin();
        o<<std::setprecision(17)<<"["<<lla.x()<<","<<lla.y()<<","<<lla.z()<<"]\\n";
        std::ofstream b(outdir_+"/joint_enu_world.txt");
        b<<std::setprecision(17)<<history_.back().first<<"\\n"<<E_W_.matrix()<<"\\n";
        o.flush();b.flush();if(!o||!b)throw std::runtime_error("C3 binding receipt failed");
        jointLog("bind",unified_fusion::map1c2m::boot_ns);
      }
    }'''),
      ('    anchorTrace("received",n,M);advancePriorAnchor();','    anchorTrace("received",n,M);advancePriorAnchor();\n    if(jointActive())drainJoint();'),
      ('  struct MapObs{double t;Pose Z;V6 sigma;};','''  bool jointActive()const{return unified_fusion::map1c3b::active(joint_mode_);}
  void jointLog(const char* event,int64_t ns,double witness=-1.,const V3& z=V3::Zero(),
                const V3& pred=V3::Zero(),const V3& sigma=V3::Zero()){
    joint_trace_<<event<<","<<ns<<","<<(history_.empty()?-1.:history_.back().first)<<","<<witness<<","<<joint_queue_.size();
    csvVector(joint_trace_,z);csvVector(joint_trace_,pred);csvVector(joint_trace_,sigma);
    joint_trace_<<"\\n";joint_trace_.flush();if(!joint_trace_)throw std::runtime_error("C3 GNSS lifecycle receipt failed");
  }
  void receiveJointFix(const Fix& m){
    using namespace unified_fusion::map1c3b;
    const int64_t ns=static_cast<int64_t>(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    const bool qualified=m.header.frame_id=="gnss_antenna"&&m.status.status==0&&m.header.stamp.nanosec<1000000000U&&
      m.position_covariance_type==Fix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    Mat C;for(int i=0;i<3;i++)for(int j=0;j<3;j++)C(i,j)=m.position_covariance[3*i+j];
    const auto v=joint_queue_.offer(ns,history_.empty()?-1.:history_.back().first,V3(m.latitude,m.longitude,m.altitude),C,qualified);
    jointLog(reason(v),ns);
    if(v==Offer::Recovery){++gnss_waiting_;return;}
    if(v!=Offer::Queued){
      ++gnss_rejected_;++joint_input_rejected_;
      if(v==Offer::Duplicate)++gnss_nonmonotonic_;
      if(v==Offer::Full)++gnss_queue_drop_;
      return;
    }
    ++gnss_admitted_;drainJoint();
  }
  void drainJoint(){
    using namespace unified_fusion::map1c3b;
    if(history_.empty())return;
    const double now=history_.back().first;
    for(;;){
      const auto next=joint_queue_.next(now,bool(map_binding_.enu()));
      if(next==Next::Empty||next==Next::Wait)return;
      if(next==Next::Expired){
        const auto a=joint_queue_.pop();++gnss_rejected_;++joint_process_rejected_;jointLog("expired",a.ns);continue;
      }
      const auto a=joint_queue_.pop();const double t=unified_fusion::map1c2m::seconds(a.ns);
      auto hi=std::lower_bound(history_.begin(),history_.end(),t,[](const auto& x,double y){return x.first<y;});
      double best=1e9,witness=-1.;
      for(const auto& k:map_keys_){const double d=std::abs(k.second-t);if(d<best){best=d;witness=k.second;}}
      if(best>.025||hi==history_.begin()||hi==history_.end()||
         t-std::prev(hi)->first>max_dt_||hi->first-t>max_dt_){
        ++gnss_rejected_;++joint_process_rejected_;jointLog("no_graph_or_state_bracket",a.ns,witness);continue;
      }
      const auto lo=std::prev(hi);const double u=(t-lo->first)/(hi->first-lo->first);
      Pose P=Pose::Identity();P.translation()=(1.-u)*lo->second.translation()+u*hi->second.translation();
      P.linear()=Eigen::Quaterniond(lo->second.linear()).slerp(u,Eigen::Quaterniond(hi->second.linear())).normalized().toRotationMatrix();
      const V3 pred=unified_fusion::map1::WorldBindings::predictedAntenna(P,antenna_);
      const V3 z=map_binding_.antennaObservationInWorld(a.e);
      const V3 sig=conservativeSigma(map_binding_,a.covariance);
      ++gnss_matched_;
      // Same HF API and fixed world as the existing GNSS factor. No heading fit,
      // new alignment variable, lever subtraction, restamping, or fake terminal IMU.
      UnaryMeasurementXDAbsolute<V3,3> obs(std::string(compatibility_.factor_label),static_cast<int>(compatibility_.rate_hz),
        "gnss_antenna","gnss_antenna_corrected",RobustNorm::Huber(gnss_huber_),t,10.,z,sig,"hf_world","hf_world");
      addUnaryPosition3AbsoluteMeasurement(obs);++gnss_submitted_;
      jointLog("submit",a.ns,witness,z,pred,sig);
    }
  }
  struct MapObs{double t;Pose Z;V6 sigma;};'''),
      ('  bool map_recorded_=false;','''  bool map_recorded_=false;
  unified_fusion::map1c3b::Mode joint_mode_=unified_fusion::map1c3b::Mode::Off;
  unified_fusion::map1c3b::FixQueue joint_queue_;
  std::ofstream joint_trace_;
  size_t joint_bind_count_=0,joint_input_rejected_=0,joint_process_rejected_=0,joint_terminal_rejected_=0;
  bool joint_shutdown_trace_ok_=true;''')]
    for a,b in edits:assert s.count(a)==1,(a,s.count(a));s=s.replace(a,b,1)
    # Reverse sequence, ensuring all inserted patches are reversible. Some new
    # strings are substrings of earlier changes, so reverse exact full matches.
    undo=s
    for a,b in reversed(edits):assert undo.count(b)==1,(b,undo.count(b));undo=undo.replace(b,a,1)
    assert undo==original
    n=source.parent/'joint_anchor_gnss.h';assert not n.exists();shutil.copyfile(H/n.name,n);source.write_text(s)
    r['source_files']['src/estimator.cpp']=sha(source);r['source_files']['src/'+n.name]=sha(n)
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (evidence/'map1c3b.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile='estimator.cpp.c2m',tofile='estimator.cpp.c3b')))
    delta=dict(parent=p['source_files']['src/estimator.cpp'],candidate=sha(source),header=sha(n),reversible=True,explicit_opt_in=True,
        legacy_default_unchanged=True,recorded_joint_candidate=True,actual_graph_verified=False,production_admission=False,promotion=False)
    (evidence/'map1c3b-source-delta.json').write_text(json.dumps(delta,indent=2)+'\n')
if __name__=='__main__':main(*sys.argv[1:])
