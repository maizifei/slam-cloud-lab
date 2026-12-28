"""Reversible live fixture adapter delta on byte-identical Map-1-A sources.
No default path, HF core, GNSS or LIO changes; map+GNSS fails closed.
"""
import difflib,hashlib,json,shutil,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sha=lambda x:hashlib.sha256(x).hexdigest()
def main(source,receipt,parent,evidence):
    source,receipt,parent,evidence=map(Path,(source,receipt,parent,evidence))
    original=source.read_bytes();p=json.loads(parent.read_text());r=json.loads(receipt.read_text())
    assert p==r and sha(original)==r['source_files']['src/estimator.cpp']=='6f9b48b3aa9e9f9edc08744823e6a77744945c79a550c10add4e4a2b84dae867'
    assert sha((source.parent/'absolute_source_contract.h').read_bytes())==r['source_files']['src/absolute_source_contract.h']
    s=original.decode()
    edits=[
      ('#include "absolute_source_contract.h"','#include "absolute_source_contract.h"\n#include "map_fixture.h"'),
      ('    source_flags_.requireExecutable();','''    const bool fixture=declare_parameter("adapter.map_fixture_only",false,source_flag_descriptor);
    if(source_flags_.map!=fixture || (fixture&&source_flags_.gnss))
      throw std::invalid_argument("Map-1-C1 requires explicit fixture-only map, GNSS disabled");
    if(fixture) map_binding_.anchorMap(unified_fusion::map1c1::fixtureBinding(),
                                      Pose::Identity(),unified_fusion::map1c1::fixtureCertificate());'''),
      ('    // Receipt is emitted by the actual C++ process','''    if(source_flags_.map){
      map_trace_.open(dir+"/map_fixture_decisions.csv");
      map_trace_<<std::setprecision(17)<<"epoch,process_state,witness,event,zx,zy,zz,sigma_rot,sigma_pos\\n";
      if(!map_trace_)throw std::runtime_error("cannot open map fixture receipt");
    }
    // Receipt is emitted by the actual C++ process'''),
      ('    if(source_flags_.gnss) gnss_sub_=create_subscription<Fix>','''    if(source_flags_.map)map_sub_=create_subscription<Odom>("/map/fixture_pose",rclcpp::QoS(100).reliable(),
        [this](Odom::ConstSharedPtr m){receiveMap(*m);});
    if(source_flags_.gnss) gnss_sub_=create_subscription<Fix>'''),
      ('    s<<"}\\n";','''    if(source_flags_.map)s<<",\\"map_seen\\":"<<map_seen_<<",\\"map_submitted\\":"<<map_submitted_
      <<",\\"map_rejected\\":"<<map_rejected_<<",\\"map_pending\\":"<<map_pending_.size();
    s<<"}\\n";'''),
      ('    drainLio();\n    processFixes();\n    recordOptimized(opt,ts);','''    drainLio();
    processFixes();
    if(source_flags_.map){
      const auto k=graphMgrPtr_->getPropagatedStateKey();
      if(map_keys_.empty()||map_keys_.back().first!=k)map_keys_.emplace_back(k,ts);
      while(!map_keys_.empty()&&ts-map_keys_.front().second>.50)map_keys_.pop_front();
      drainMap();
    }
    recordOptimized(opt,ts);'''),
      ('  V3 vec3(const std::string& key','''  struct MapObs{double t;Pose Z;V6 sigma;};
  void mapLog(double t,double w,const char* ev,const Pose& Z=Pose::Identity(),const V6& sigma=V6::Zero()){
    const double state=history_.empty()?-1.:history_.back().first;
    map_trace_<<t<<","<<state<<","<<w<<","<<ev<<","<<Z.translation().x()<<","
              <<Z.translation().y()<<","<<Z.translation().z()<<","<<sigma(0)<<","<<sigma(3)<<"\\n";
    map_trace_.flush();if(!map_trace_)throw std::runtime_error("map fixture trace failed");
  }
  void rejectMap(double t,const char* why){++map_rejected_;mapLog(t,-1.,why);}
  void receiveMap(const Odom& m){
    ++map_seen_;const double t=stamp(m.header.stamp);
    if(m.header.frame_id!="synthetic_map_v1"||m.child_frame_id!="imu"){rejectMap(t,"wrong_frame");return;}
    if(!std::isfinite(t)||t<=0.||t<=last_map_epoch_){rejectMap(t,"nonmonotonic");return;}
    const auto& q=m.pose.pose.orientation;
    Eigen::Quaterniond Q(q.w,q.x,q.y,q.z);
    if(!Q.coeffs().allFinite()||std::abs(Q.norm()-1.)>1e-5){rejectMap(t,"invalid_pose");return;}
    Pose M;try{M=pose(m);}catch(const std::exception&){rejectMap(t,"invalid_pose");return;}
    V6 S;
    if(!unified_fusion::map1c1::sigma(m.pose.covariance,S)){rejectMap(t,"invalid_covariance");return;}
    if(history_.empty()||map_keys_.empty()||t<history_.back().first-.50||t>history_.back().first+.50){
      rejectMap(t,"outside_support");return;
    }
    if(map_pending_.size()>=20){rejectMap(t,"queue_full");return;}
    last_map_epoch_=t;
    map_pending_.push_back({t,map_binding_.mapObservationInWorld(M),S});drainMap();
  }
  void drainMap(){
    if(history_.empty())return;
    const double now=history_.back().first;
    while(!map_pending_.empty()&&map_pending_.front().t<=now){
      auto a=map_pending_.front();
      double best=1e9,w=-1.;
      for(const auto& k:map_keys_){const double d=std::abs(k.second-a.t);if(d<best){best=d;w=k.second;}}
      if(best>.025){if(now<a.t+.025)return;map_pending_.pop_front();rejectMap(a.t,"no_graph_key");continue;}
      map_pending_.pop_front();
      auto hi=std::lower_bound(history_.begin(),history_.end(),a.t,[](const auto& x,double t){return x.first<t;});
      if(hi==history_.end()){rejectMap(a.t,"no_state");continue;}
      auto used=hi;if(hi!=history_.begin()){auto lo=std::prev(hi);if(a.t-lo->first<hi->first-a.t)used=lo;}
      if(std::abs(used->first-a.t)>.025){rejectMap(a.t,"no_state");continue;}
      if(!unified_fusion::map1c1::plausible(used->second,a.Z)){rejectMap(a.t,"innovation");continue;}
      // Both reference and world are hf_world: no free map-to-world alignment variable.
      UnaryMeasurementXDAbsolute<Pose,6> obs("MapAbsolute",1,"imu","imu_corrected",
          RobustNorm::Huber(3.),a.t,10.,a.Z,a.sigma,"hf_world","hf_world");
      addUnaryPose3AbsoluteMeasurement(obs);++map_submitted_;
      mapLog(a.t,w,"submit",a.Z,a.sigma);
    }
  }
  V3 vec3(const std::string& key'''),
      ('  unified_fusion::map1::SourceFlags source_flags_;','''  unified_fusion::map1::SourceFlags source_flags_;
  unified_fusion::map1::WorldBindings map_binding_{"hf_world"};
  rclcpp::Subscription<Odom>::SharedPtr map_sub_;
  std::deque<MapObs> map_pending_;
  std::deque<std::pair<uint64_t,double>> map_keys_;
  std::ofstream map_trace_;
  double last_map_epoch_=-1.;
  size_t map_seen_=0,map_submitted_=0,map_rejected_=0;''')]
    for a,b in edits:
        assert s.count(a)==1,(a,s.count(a));s=s.replace(a,b,1)
    undo=s
    for a,b in reversed(edits):
        assert undo.count(b)==1;undo=undo.replace(b,a,1)
    assert undo.encode()==original
    h=source.parent/'map_fixture.h';assert not h.exists();shutil.copyfile(H/h.name,h);source.write_text(s)
    r['source_files']['src/estimator.cpp']=sha(source.read_bytes());r['source_files']['src/'+h.name]=sha(h.read_bytes())
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (evidence/'map1c1.patch').write_text(''.join(difflib.unified_diff(original.decode().splitlines(True),s.splitlines(True),fromfile='estimator.cpp.map1a',tofile='estimator.cpp.map1c1')))
    (evidence/'map1c1-source-delta.json').write_text(json.dumps(dict(parent=sha(original),candidate=sha(source.read_bytes()),header=sha(h.read_bytes()),reversible=True,fixture_only=True,live_map_factor=True,production_admission=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':main(*sys.argv[1:])
