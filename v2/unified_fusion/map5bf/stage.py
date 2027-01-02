"""Reconstruct byte-identical 4Y before applying a scoped adapter-only delta."""
import json,hashlib,difflib,sys,shutil
from pathlib import Path
H=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def edit(s,a,b):
 assert s.count(a)==1,(a,s.count(a));return s.replace(a,b,1)
def stage(src,receipt,parent,out):
 r=json.loads(receipt.read_text());f=json.loads(parent.read_text());assert r==f
 for k,v in r['source_files'].items():assert sha(src.parent/k)==v,k
 e=src/'estimator.cpp';h=src/'diagnostic_policy.h';assert not h.exists()
 x=e.read_text();s=x
 s=edit(s,'#include "dataset_joint_contract.h"','#include "dataset_joint_contract.h"\n#include "diagnostic_policy.h"')
 s=edit(s,'    dataset_joint_=joint_request=="dataset_joint"||joint_request=="dataset_anchor_only";','''    dataset_joint_=joint_request=="dataset_joint"||joint_request=="dataset_anchor_only";
    diag_map_age_=declare_parameter<double>("adapter.dataset_diag_map_age_s",.5,source_flag_descriptor);
    diag_map_recovery_=declare_parameter<bool>("adapter.dataset_diag_map_recovery",false,source_flag_descriptor);
    unified_fusion::map5bf::verifyScope(diag_map_age_,diag_map_recovery_,map_recorded_&&source_flags_.map&&!source_flags_.gnss&&!fixture&&joint_request=="off");''')
 s=edit(s,'      const auto mode=declare_parameter("adapter.map_anchor_mode",std::string("legacy"),source_flag_descriptor);','''      const auto mode=declare_parameter("adapter.map_anchor_mode",std::string("legacy"),source_flag_descriptor);
      if((diag_map_age_!=.5||diag_map_recovery_)&&mode!="dataset_diagnostic")
        throw std::invalid_argument("Map5BF requires dataset diagnostic anchor mode");''')
 s=edit(s,'while(!map_keys_.empty()&&ts-map_keys_.front().second>.50)map_keys_.pop_front();','while(!map_keys_.empty()&&ts-map_keys_.front().second>diag_map_age_)map_keys_.pop_front();')
 s=edit(s,'t<history_.back().first-.50||t>history_.back().first+.50','t<history_.back().first-diag_map_age_||t>history_.back().first+.50')
 s=edit(s,'        if(!map_callback_trace_||!map_innovation_trace_)throw std::runtime_error("map prior trace open failed");','''        if(!map_callback_trace_||!map_innovation_trace_)throw std::runtime_error("map prior trace open failed");
        if(diag_map_recovery_){
          map_recovery_trace_.open(dir+"/map_recovery_decisions.csv");
          map_recovery_trace_<<std::setprecision(17)<<"epoch,nominal,recovery,witnesses,consensus_pos_m,consensus_rot_rad\\n";
          if(!map_recovery_trace_)throw std::runtime_error("map recovery trace open failed");
        }''')
 s=edit(s,'      const bool plausible=unified_fusion::map1c1::plausible(used->second,a.Z);','''      const bool nominal=unified_fusion::map1c1::plausible(used->second,a.Z);
      auto recovery=unified_fusion::map5bf::Decision{};
      if(diag_map_recovery_){
        recovery=diag_recovery_policy_.evaluate(a.t,used->second,a.Z,nominal,
                   unified_fusion::map1c2m::seconds(prior_anchor_.approvalEpoch()));
        map_recovery_trace_<<a.t<<","<<int(nominal)<<","<<int(recovery.recovery)<<","<<recovery.witnesses<<","
                           <<recovery.consensus_pos<<","<<recovery.consensus_rot<<"\\n";
        map_recovery_trace_.flush();
        if(!map_recovery_trace_)throw std::runtime_error("map recovery trace failed");
        if(recovery.recovery)a.sigma.tail<3>()*=3.;
      }
      const bool plausible=nominal||recovery.recovery;''')
 s=edit(s,'  bool map_recorded_=false;','''  bool map_recorded_=false;
  double diag_map_age_=.5;
  bool diag_map_recovery_=false;
  unified_fusion::map5bf::Recovery diag_recovery_policy_;
  std::ofstream map_recovery_trace_;''')
 shutil.copyfile(H/h.name,h);e.write_text(s)
 for p in (e,h):r['source_files']['src/'+p.name]=sha(p)
 receipt.write_text(json.dumps(r,indent=2)+'\n')
 (out/'map5bf.patch').write_text(''.join(difflib.unified_diff(x.splitlines(True),s.splitlines(True),fromfile='estimator.cpp.map4y',tofile='estimator.cpp.map5bf')))
 (out/'map5bf-source-delta.json').write_text(json.dumps(dict(stage='Map5BF',parent_source=f['source_files'],candidate_source=r['source_files'],hf_core_changed=False,legacy_defaults_unchanged=True,diagnostic_scope_only=True,promotion=False),indent=2)+'\n')
if __name__=='__main__':stage(*map(Path,sys.argv[1:]))
