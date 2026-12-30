"""Candidate only: opt-in dataset-specific diagnostic anchor on exact C3 source.
Core, all old defaults, and frozen joint mode stay unchanged."""
import difflib,hashlib,json,sys
from pathlib import Path
def digest(s):return hashlib.sha256(s.encode()).hexdigest()
def edit(s,old,new):
    assert s.count(old)==1,(old,s.count(old));return s.replace(old,new,1)
def main(src,receipt,out):
    src=Path(src);receipt=Path(receipt);out=Path(out)
    r=json.loads(receipt.read_text());p=src/'estimator.cpp';h=src/'recorded_anchor.h'
    a=p.read_text();b=h.read_text()
    assert digest(a)=='03f82f0dc63b2e63492359b9fbf830ea0d2775eaaf891eb5d56392ebd5c0a926'
    assert digest(a)==r['source_files']['src/estimator.cpp'] and digest(b)==r['source_files']['src/recorded_anchor.h']
    s=edit(a,'''      if(id!=unified_fusion::map1c2m::b1_report)throw std::invalid_argument("Map-1-C2 B1 receipt mismatch");''','''      const auto mode=declare_parameter("adapter.map_anchor_mode",std::string("legacy"),source_flag_descriptor);
      if(mode=="legacy"){
        if(id!=unified_fusion::map1c2m::b1_report)throw std::invalid_argument("Map-1-C2 B1 receipt mismatch");
      }else if(mode=="dataset_diagnostic"){
        if(jointActive()||source_flags_.gnss||!map_recorded_||!source_flags_.map)
          throw std::invalid_argument("dataset diagnostic anchor requires recorded map only; GNSS and joint disabled");
        const auto boot=declare_parameter("adapter.map_anchor_boot_ns",int64_t(0),source_flag_descriptor);
        const auto approval=declare_parameter("adapter.map_anchor_approval_ns",int64_t(0),source_flag_descriptor);
        const auto asset=declare_parameter("adapter.map_anchor_asset_sha256",std::string(""),source_flag_descriptor);
        const auto seed=declare_parameter("adapter.map_anchor_seed_id",std::string(""),source_flag_descriptor);
        const auto checks=declare_parameter("adapter.map_anchor_validation_ids",std::vector<std::string>{},source_flag_descriptor);
        prior_anchor_.configureDiagnostic(boot,approval,id,asset,seed,checks);
      }else throw std::invalid_argument("unknown map anchor mode");''')
    # All references in estimator source (not joint queue policy header).
    for old,new,n in [('unified_fusion::map1c2m::boot_ns','prior_anchor_.bootEpoch()',4),('unified_fusion::map1c2m::approval_ns','prior_anchor_.approvalEpoch()',1)]:
        assert s.count(old)==n,(old,s.count(old));s=s.replace(old,new)
    t=edit(b,'#include <cstring>','#include <cstring>\n#include <vector>')
    t=edit(t,'  // Only an in-process bracket may be captured;', '''  int64_t bootEpoch()const{return boot_;}
  int64_t approvalEpoch()const{return approval_;}
  static bool hexSha(const std::string& x){
    return x.size()==64&&x.find_first_not_of("0123456789abcdef")==std::string::npos;
  }
  // Provenance-only mechanism certificate, not a physical accuracy or
  // covariance certificate. Must not enable GNSS/joint in this mode.
  void configureDiagnostic(int64_t boot,int64_t approval,const std::string& id,
                           const std::string& asset,const std::string& seed,
                           const std::vector<std::string>& checks){
    if(configured_||w_||z_||bound_||boot<=0||approval<=boot||
       approval-boot<100000000LL||approval-boot>2000000000LL||
       !hexSha(id)||!hexSha(asset)||seed.empty()||checks.size()<3)
      throw std::invalid_argument("invalid diagnostic anchor contract");
    std::set<std::string> validation(checks.begin(),checks.end());
    if(validation.size()!=checks.size())throw std::invalid_argument("duplicate validation identity");
    Certificate c{id,"map","hf_world",asset,"dataset-diagnostic-known-seed",{seed},validation,true,true};
    c.check("map","hf_world");boot_=boot;approval_=approval;cert_=std::move(c);configured_=true;
  }
  // Only an in-process bracket may be captured;''')
    t=t.replace('seconds(boot_ns)','seconds(boot_)').replace('stamp!=boot_ns','stamp!=boot_').replace('seconds(approval_ns)','seconds(approval_)')
    t=edit(t,'world.anchorMap(*z_,*w_,certificate());','world.anchorMap(*z_,*w_,cert_);')
    t=edit(t,'  std::optional<Pose> w_,z_;','  int64_t boot_=boot_ns,approval_=approval_ns;\n  Certificate cert_=certificate();\n  bool configured_=false;\n  std::optional<Pose> w_,z_;')
    for path,x,y in [(p,a,s),(h,b,t)]:
        path.write_text(y);r['source_files']['src/'+path.name]=digest(y)
        (out/(path.name+'.map4f.patch')).write_text(''.join(difflib.unified_diff(x.splitlines(True),y.splitlines(True),fromfile=path.name+'.frozen',tofile=path.name+'.diagnostic')))
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (out/'map4f-anchor-delta.json').write_text(json.dumps(dict(parent_estimator=digest(a),candidate_estimator=digest(s),parent_header=digest(b),candidate_header=digest(t),legacy_default_unchanged=True,gnss_joint_diagnostic_rejected=True,hf_core_changed=False,formal_accuracy=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':main(*sys.argv[1:])
