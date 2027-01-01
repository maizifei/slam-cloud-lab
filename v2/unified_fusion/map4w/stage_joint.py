"""Opt-in, exact-contract-scoped joint diagnostic. Stage only after Map4F.
No change to HF core, legacy default or old Construction joint mode.
"""
import json,hashlib,difflib,sys
from pathlib import Path
H=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def change(s,a,b):
    assert s.count(a)==1,(a,s.count(a));return s.replace(a,b,1)
def header(c,digest):
    def s(x):return json.dumps(str(x))
    def L(v):return ','.join(s(x) for x in v)
    return '''#pragma once
#include "joint_anchor_gnss.h"
#include <algorithm>
namespace unified_fusion::map4w {
using namespace unified_fusion::map1;
constexpr const char* georef_id='''+s(digest)+''';
constexpr const char* tape_id='''+s(c['gnss_cdr_sha256'])+''';
constexpr const char* asset='''+s(c['source_map_sha256'])+''';
constexpr const char* map_report='''+s(c['query_shadow_sha256'])+''';
constexpr const char* seed_id='''+s(c['seed_id'])+''';
constexpr int64_t boot_ns='''+str(c['boot_ns'])+'''LL, approval_ns='''+str(c['approval_ns'])+'''LL;
inline Vec origin(){return Vec('''+','.join(format(x,'.17g') for x in c['origin_lat_lon_ellipsoid_h'])+''');}
inline std::vector<std::string> checks(){return {'''+L(c['validation_ids'])+'''};}
inline void verifyReceipt(const std::string& g,const std::string& t){
  if(g!=georef_id||t!=tape_id)throw std::invalid_argument("Map4W exact diagnostic georef/CDR mismatch");
}
inline void verifyAnchor(int64_t b,int64_t a,const std::string& id,const std::string& map,
                         const std::string& seed,const std::vector<std::string>& v){
  if(b!=boot_ns||a!=approval_ns||id!=map_report||map!=asset||seed!=seed_id||v!=checks())
    throw std::invalid_argument("Map4W exact diagnostic anchor mismatch");
}
inline Certificate certificate(){return {georef_id,"enu_from_map","hf_world",asset,
  "source common ENU; source-survey-only diagnostic, not formal accuracy",
  {'''+L(['source-GNSS-batch:'+c['source_batch_report_sha256']])+'''},{'''+L(['source-held:'+x for x in c['source_heldout_ids']])+'''},true,true};}
inline void deriveOnce(WorldBindings& w){w.deriveENU(Pose::Identity(),certificate());}
inline Mat covarianceFloor(const Mat& c){
  Mat z=c;z(0,0)=std::max(z(0,0),.25);z(1,1)=std::max(z(1,1),.25);z(2,2)=std::max(z(2,2),.5625);return z;
}
}
'''
def main(src,receipt,parent,out):
    r=json.loads(receipt.read_text());pr=json.loads(parent.read_text());assert r==pr
    for k,v in r['source_files'].items():assert sha(src.parent/k)==v,k
    c=json.loads((H/'CONTRACT.json').read_text());assert c['source_survey_gate_only'] and not c['formal_accuracy'] and not c['query_truth_used']
    e=src/'estimator.cpp';j=src/'joint_anchor_gnss.h';n=src/'dataset_joint_contract.h';assert not n.exists()
    assert sha(e)=='5a48a24e2079664e28242dd1cc4acf7725c31817a6775321ac56d76611230126' and sha(j)=='b583d45352dd919dfb8c9625785b0fccba67bd3da589b92e0733b015c11ecde9'
    x=e.read_text();y=j.read_text();a=x;b=y
    a=change(a,'#include "joint_anchor_gnss.h"','#include "joint_anchor_gnss.h"\n#include "dataset_joint_contract.h"')
    a=change(a,'''    joint_mode_=unified_fusion::map1c3b::select(
      declare_parameter("adapter.joint_map_enu_mode",std::string("off"),source_flag_descriptor),
      source_flags_.gnss,source_flags_.map,fixture,map_recorded_);
    if(jointActive()){
      unified_fusion::map1c3b::verifyReceipt(
        declare_parameter("adapter.joint_georef_sha256",std::string(""),source_flag_descriptor),
        declare_parameter("adapter.joint_gnss_tape_sha256",std::string(""),source_flag_descriptor));
    }''','''    const auto joint_request=declare_parameter("adapter.joint_map_enu_mode",std::string("off"),source_flag_descriptor);
    dataset_joint_=joint_request=="dataset_joint"||joint_request=="dataset_anchor_only";
    joint_mode_=unified_fusion::map1c3b::select(
      dataset_joint_?(joint_request=="dataset_joint"?"joint":"anchor_only"):joint_request,
      source_flags_.gnss,source_flags_.map,fixture,map_recorded_);
    if(jointActive()){
      const auto g=declare_parameter("adapter.joint_georef_sha256",std::string(""),source_flag_descriptor);
      const auto t=declare_parameter("adapter.joint_gnss_tape_sha256",std::string(""),source_flag_descriptor);
      if(dataset_joint_){
        unified_fusion::map4w::verifyReceipt(g,t);
        joint_queue_.configureDiagnostic(unified_fusion::map4w::approval_ns,unified_fusion::map4w::origin());
      }else unified_fusion::map1c3b::verifyReceipt(g,t);
    }''')
    a=change(a,'''      if(mode=="legacy"){
        if(id!=unified_fusion::map1c2m::b1_report)throw std::invalid_argument("Map-1-C2 B1 receipt mismatch");
      }else if(mode=="dataset_diagnostic"){
        if(jointActive()||source_flags_.gnss||!map_recorded_||!source_flags_.map)
          throw std::invalid_argument("dataset diagnostic anchor requires recorded map only; GNSS and joint disabled");''','''      if(mode=="legacy"){
        if(dataset_joint_||id!=unified_fusion::map1c2m::b1_report)throw std::invalid_argument("Map-1-C2 B1 receipt mismatch");
      }else if(mode=="dataset_diagnostic"||mode=="dataset_joint_diagnostic"){
        const bool dj=mode=="dataset_joint_diagnostic";
        if(dj!=dataset_joint_||(dj?(!jointActive()||!source_flags_.gnss):
           (jointActive()||source_flags_.gnss||!map_recorded_||!source_flags_.map)))
          throw std::invalid_argument("diagnostic anchor scope mismatch");''')
    a=change(a,'        prior_anchor_.configureDiagnostic(boot,approval,id,asset,seed,checks);','''        if(dj)unified_fusion::map4w::verifyAnchor(boot,approval,id,asset,seed,checks);
        prior_anchor_.configureDiagnostic(boot,approval,id,asset,seed,checks);''')
    a=change(a,'        unified_fusion::map1c3b::deriveOnce(map_binding_);','''        if(dataset_joint_)unified_fusion::map4w::deriveOnce(map_binding_);
        else unified_fusion::map1c3b::deriveOnce(map_binding_);''')
    a=change(a,'        const auto lla=unified_fusion::map1c3b::origin();','        const auto lla=dataset_joint_?unified_fusion::map4w::origin():unified_fusion::map1c3b::origin();')
    a=change(a,'      const V3 sig=conservativeSigma(map_binding_,a.covariance);','''      const V3 sig=conservativeSigma(map_binding_,dataset_joint_?unified_fusion::map4w::covarianceFloor(a.covariance):a.covariance);''')
    a=change(a,'  unified_fusion::map1c3b::FixQueue joint_queue_;','  bool dataset_joint_=false;\n  unified_fusion::map1c3b::FixQueue joint_queue_;')
    b=change(b,'''inline Vec fixedENU(const Vec& lla){
  const Vec o=origin();const double p=o.x()*pi/180.,l=o.y()*pi/180.;''','''inline Vec fixedENUAt(const Vec& lla,const Vec& o){
  const double p=o.x()*pi/180.,l=o.y()*pi/180.;''')
    b=change(b,'inline void deriveOnce(WorldBindings& b)', 'inline Vec fixedENU(const Vec& lla){return fixedENUAt(lla,origin());}\ninline void deriveOnce(WorldBindings& b)')
    b=change(b,'class FixQueue {\n public:', '''class FixQueue {
 public:
  void configureDiagnostic(int64_t approval,const Vec& fixed_origin){
    if(configured_||last_>=0||!q_.empty()||approval<=0||!fixed_origin.allFinite())
      throw std::invalid_argument("invalid joint diagnostic queue scope");
    (void)ecef(fixed_origin);approval_=approval;origin_=fixed_origin;configured_=true;
  }''')
    b=change(b,'    if(ns<=map1c2m::approval_ns)return Offer::Epoch;','    if(ns<=approval_)return Offer::Epoch;')
    b=change(b,'    Vec e;try{e=fixedENU(lla);}','    Vec e;try{e=fixedENUAt(lla,origin_);}')
    b=change(b,'  int64_t last_=-1;','  int64_t approval_=map1c2m::approval_ns;\n  Vec origin_=origin();\n  bool configured_=false;\n  int64_t last_=-1;')
    n.write_text(header(c,sha(H/'CONTRACT.json')))
    for p,old,new in [(e,x,a),(j,y,b)]:
        p.write_text(new);(out/(p.name+'.map4w.patch')).write_text(''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile=p.name+'.map4f',tofile=p.name+'.map4w')))
    for p in (e,j,n):r['source_files']['src/'+p.name]=sha(p)
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (out/'map4w-joint-delta.json').write_text(json.dumps(dict(contract_sha256=sha(H/'CONTRACT.json'),parent_source=pr['source_files'],candidate_source=r['source_files'],hf_core_changed=False,legacy_default_preserved=True,source_survey_only=True,formal_accuracy=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
