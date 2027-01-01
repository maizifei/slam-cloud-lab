"""Stage immutable diagnostic GNSS sigma-floor profiles after the exact Map4W receipt."""
import sys,json,hashlib,difflib
from pathlib import Path
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def replace(s,a,b):
    assert s.count(a)==1,(a,s.count(a));return s.replace(a,b,1)
def stage(src,receipt,out):
    r=json.loads(receipt.read_text());old=json.loads((out/'map4w-joint-delta.json').read_text())
    assert r['source_files']==old['candidate_source'] and not old['hf_core_changed']
    for k,v in r['source_files'].items():assert sha(src.parent/k)==v,k
    e=src/'estimator.cpp';h=src/'dataset_joint_contract.h'
    x=e.read_text();q=h.read_text()
    a=replace(x,'    dataset_joint_=joint_request=="dataset_joint"||joint_request=="dataset_anchor_only";','''    dataset_joint_=joint_request=="dataset_joint"||joint_request=="dataset_anchor_only";
    dataset_diag_gnss_sigma_scale_=declare_parameter<int64_t>("adapter.dataset_diag_gnss_sigma_scale",1,source_flag_descriptor);
    unified_fusion::map4w::verifySigmaScale(dataset_diag_gnss_sigma_scale_,dataset_joint_);''')
    a=replace(a,'unified_fusion::map4w::covarianceFloor(a.covariance)','unified_fusion::map4w::covarianceFloor(a.covariance,dataset_diag_gnss_sigma_scale_)')
    a=replace(a,'  bool dataset_joint_=false;','  bool dataset_joint_=false;\n  int64_t dataset_diag_gnss_sigma_scale_=1;')
    b=replace(q,'''inline Mat covarianceFloor(const Mat& c){
  Mat z=c;z(0,0)=std::max(z(0,0),.25);z(1,1)=std::max(z(1,1),.25);z(2,2)=std::max(z(2,2),.5625);return z;
}''','''inline void verifySigmaScale(int64_t scale,bool dataset){
  if((scale!=1&&scale!=2&&scale!=4)||(!dataset&&scale!=1))
    throw std::invalid_argument("Map4Y diagnostic sigma profile scope mismatch");
}
inline Mat covarianceFloor(const Mat& c,int64_t scale=1){
  verifySigmaScale(scale,true);const double k=double(scale*scale);
  Mat z=c;z(0,0)=std::max(z(0,0),.25*k);z(1,1)=std::max(z(1,1),.25*k);z(2,2)=std::max(z(2,2),.5625*k);return z;
}''')
    for p,prev,new in [(e,x,a),(h,q,b)]:
        p.write_text(new);(out/(p.name+'.map4y.patch')).write_text(''.join(difflib.unified_diff(prev.splitlines(True),new.splitlines(True),fromfile=p.name+'.map4w',tofile=p.name+'.map4y')))
        r['source_files']['src/'+p.name]=sha(p)
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (out/'map4y-weight-delta.json').write_text(json.dumps(dict(stage='Map-4Y',base_contract_sha256=old['contract_sha256'],parent_source=old['candidate_source'],candidate_source=r['source_files'],allowed_scales=[1,2,4],default_scale=1,only_exact_dataset_joint_or_anchor=True,hf_core_changed=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':stage(*map(Path,sys.argv[1:]))
