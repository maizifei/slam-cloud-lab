#include "dataset_joint_contract.h"
#include <cassert>
#include <iostream>
namespace w=unified_fusion::map4w;
using namespace unified_fusion::map1;
int main(){
  Mat c=Mat::Identity()*.01;
  for(int64_t s:{1,2,4}){
    w::verifySigmaScale(s,true);Mat z=w::covarianceFloor(c,s);
    assert(z.diagonal().isApprox(Vec(.25,.25,.5625)*double(s*s),1e-12));
  }
  assert(w::covarianceFloor(c).isApprox(w::covarianceFloor(c,1),1e-12));
  Mat high=Mat::Identity()*100.;assert(w::covarianceFloor(high,4).isApprox(high,1e-12));
  for(int64_t s:{0,3,5}){bool bad=false;try{w::verifySigmaScale(s,true);}catch(const std::invalid_argument&){bad=true;}assert(bad);}
  for(int64_t s:{2,4}){bool bad=false;try{w::verifySigmaScale(s,false);}catch(const std::invalid_argument&){bad=true;}assert(bad);}
  w::verifySigmaScale(1,false);
  std::cout<<"Map4Y squared sigma floor, baseline default and scope verified\n";
}
