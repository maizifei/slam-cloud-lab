"""Reversible nonproduction recorded-prior adapter delta on exact C1-R1 source."""
import difflib, hashlib, json, shutil, sys
from pathlib import Path
H=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def main(source,receipt,parent,evidence):
    source,receipt,parent,evidence=map(Path,(source,receipt,parent,evidence))
    r=json.loads(receipt.read_text());p=json.loads(parent.read_text());assert r==p
    assert sha(source)==p['source_files']['src/estimator.cpp']=='d1e6d8b60158d4b6903aacd1f58f3cd6d749d23aa3c5e5117a90bc118ffa15e6'
    for n in ('absolute_source_contract.h','map_fixture.h'):assert sha(source.parent/n)==p['source_files']['src/'+n]
    original=source.read_text();s=original
    edits=[
      ('#include "map_fixture.h"','#include "map_fixture.h"\n#include "recorded_anchor.h"'),
      ('''    if(source_flags_.map!=fixture || (fixture&&source_flags_.gnss))
      throw std::invalid_argument("Map-1-C1 requires explicit fixture-only map, GNSS disabled");''','''    map_recorded_=declare_parameter("adapter.map_recorded_prior_only",false,source_flag_descriptor);
    if((fixture&&map_recorded_)||source_flags_.map!=(fixture||map_recorded_)||(source_flags_.map&&source_flags_.gnss))
      throw std::invalid_argument("Map-1-C2 requires one explicit map mode and GNSS disabled");
    if(map_recorded_){
      const auto id=declare_parameter("adapter.map_b1_report_sha256",std::string(""),source_flag_descriptor);
      if(id!=unified_fusion::map1c2m::b1_report)throw std::invalid_argument("Map-1-C2 B1 receipt mismatch");
    }'''),
      ('      map_trace_.open(dir+"/map_fixture_decisions.csv");','''      map_trace_.open(dir+(map_recorded_?"/map_prior_decisions.csv":"/map_fixture_decisions.csv"));
      if(map_recorded_){
        map_anchor_trace_.open(dir+"/map_prior_anchor.csv");
        map_anchor_trace_<<std::setprecision(17)<<"event,source_ns,state_s,lo_s,hi_s,tx,ty,tz,qx,qy,qz,qw\\n";
        map_callback_trace_.open(dir+"/map_prior_received_ns.txt");
        map_innovation_trace_.open(dir+"/map_prior_innovation.csv");
        map_innovation_trace_<<std::setprecision(17)<<"epoch,graph_key_witness_s,position_m,rotation_rad,pass\\n";
        if(!map_anchor_trace_||!map_callback_trace_||!map_innovation_trace_)throw std::runtime_error("map prior trace open failed");
      }'''),
      ('if(source_flags_.map)map_sub_=create_subscription<Odom>("/map/fixture_pose",','''if(map_recorded_)map_anchor_sub_=create_subscription<Odom>("/map/prior_anchor",rclcpp::QoS(10).reliable(),
        [this](Odom::ConstSharedPtr m){receivePriorAnchor(*m);});
    if(source_flags_.map)map_sub_=create_subscription<Odom>(map_recorded_?"/map/prior_pose":"/map/fixture_pose",'''),
      ('      drainMap();\n    }\n    recordOptimized(opt,ts);','''      if(map_recorded_)advancePriorAnchor();
      drainMap();
    }
    recordOptimized(opt,ts);'''),
      ('  struct MapObs{double t;Pose Z;V6 sigma;};','''  static int64_t mapStampNs(const Odom& m){
    return static_cast<int64_t>(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
  }
  void anchorTrace(const char* ev,int64_t n,const Pose& P=Pose::Identity()){
    const double st=history_.empty()?-1.:history_.back().first;
    const Eigen::Quaterniond q(P.linear());
    map_anchor_trace_<<ev<<","<<n<<","<<st<<","<<prior_anchor_.lo()<<","<<prior_anchor_.hi()<<","
      <<P.translation().x()<<","<<P.translation().y()<<","<<P.translation().z()<<","
      <<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w()<<"\\n";
    map_anchor_trace_.flush();if(!map_anchor_trace_)throw std::runtime_error("map prior anchor trace failed");
  }
  void advancePriorAnchor(){
    if(history_.empty())return;
    const double t=unified_fusion::map1c2m::seconds(unified_fusion::map1c2m::boot_ns);
    if(!prior_anchor_.captured()&&history_.size()>=2&&history_.back().first>=t){
      auto hi=std::lower_bound(history_.begin(),history_.end(),t,[](const auto& x,double y){return x.first<y;});
      if(hi!=history_.begin()&&hi!=history_.end()){
        const auto lo=std::prev(hi);
        if(prior_anchor_.capture(lo->first,lo->second,hi->first,hi->second))
          anchorTrace("capture",unified_fusion::map1c2m::boot_ns,prior_anchor_.witness());
      }
    }
    if(prior_anchor_.bind(history_.back().first,map_binding_))
      anchorTrace("bound",unified_fusion::map1c2m::boot_ns,map_binding_.map()->T_FW);
  }
  void receivePriorAnchor(const Odom& m){
    const auto n=mapStampNs(m);
    if(m.header.frame_id!="prior_map"||m.child_frame_id!="imu"||history_.empty()){
      anchorTrace("reject_frame_or_state",n);return;
    }
    const auto& q=m.pose.pose.orientation;
    Eigen::Quaterniond Q(q.w,q.x,q.y,q.z);
    if(!Q.coeffs().allFinite()||std::abs(Q.norm()-1.)>1e-5){anchorTrace("reject_pose",n);return;}
    Pose M;try{M=pose(m);}catch(const std::exception&){anchorTrace("reject_pose",n);return;}
    if(!prior_anchor_.receive(n,history_.back().first,M)){anchorTrace("reject_epoch_or_duplicate",n);return;}
    anchorTrace("received",n,M);advancePriorAnchor();
  }
  struct MapObs{double t;Pose Z;V6 sigma;};'''),
      ('    if(m.header.frame_id!="synthetic_map_v1"||m.child_frame_id!="imu"){rejectMap(t,"wrong_frame");return;}','''    if(map_recorded_){
      map_callback_trace_<<mapStampNs(m)<<"\\n";map_callback_trace_.flush();
      if(!map_callback_trace_)throw std::runtime_error("map prior callback trace failed");
    }
    if(m.header.frame_id!=(map_recorded_?"prior_map":"synthetic_map_v1")||m.child_frame_id!="imu"){rejectMap(t,"wrong_frame");return;}
    if(map_recorded_&&(!prior_anchor_.bound()||mapStampNs(m)<=unified_fusion::map1c2m::approval_ns)){
      rejectMap(t,"unbound_or_preapproval");return;
    }'''),
      ('      if(!unified_fusion::map1c1::plausible(used->second,a.Z)){rejectMap(a.t,"innovation");continue;}','''      const bool plausible=unified_fusion::map1c1::plausible(used->second,a.Z);
      if(map_recorded_){
        map_innovation_trace_<<a.t<<","<<w<<","<<(used->second.translation()-a.Z.translation()).norm()<<","
          <<Eigen::AngleAxisd(used->second.linear().transpose()*a.Z.linear()).angle()<<","<<int(plausible)<<"\\n";
        map_innovation_trace_.flush();
        if(!map_innovation_trace_)throw std::runtime_error("map prior innovation trace failed");
      }
      if(!plausible){rejectMap(a.t,"innovation");continue;}'''),
      ('  std::ofstream map_trace_;','''  std::ofstream map_trace_;
  bool map_recorded_=false;
  unified_fusion::map1c2m::RecordedAnchor prior_anchor_;
  rclcpp::Subscription<Odom>::SharedPtr map_anchor_sub_;
  std::ofstream map_anchor_trace_,map_callback_trace_,map_innovation_trace_;''')]
    for a,b in edits:assert s.count(a)==1,(a,s.count(a));s=s.replace(a,b,1)
    undo=s
    for a,b in reversed(edits):assert undo.count(b)==1;undo=undo.replace(b,a,1)
    assert undo==original
    n=source.parent/'recorded_anchor.h';assert not n.exists();shutil.copyfile(H/n.name,n);source.write_text(s)
    r['source_files']['src/estimator.cpp']=sha(source);r['source_files']['src/'+n.name]=sha(n)
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (evidence/'map1c2m.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile='estimator.cpp.c1',tofile='estimator.cpp.c2m')))
    (evidence/'map1c2m-source-delta.json').write_text(json.dumps(dict(parent=p['source_files']['src/estimator.cpp'],candidate=sha(source),header=sha(n),reversible=True,recorded_map_only=True,gnss_off=True,production_admission=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':main(*sys.argv[1:])
