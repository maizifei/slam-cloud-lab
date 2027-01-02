#pragma once
#include <Eigen/Geometry>
#include <deque>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace unified_fusion::map5bf {
using Pose=Eigen::Isometry3d;
inline void verifyScope(double age,bool recovery,bool scope){
  if((age!=.5&&age!=2.5)||((age!=.5||recovery)&&!scope))
    throw std::invalid_argument("Map5BF map diagnostic scope or age mismatch");
}
struct Decision { bool recovery=false; double consensus_pos=-1.,consensus_rot=-1.; int witnesses=0; };
class Recovery {
  struct Witness { double t; Pose P,Z; };
  std::deque<Witness> q_;
  double last_regular_=-1.;
 public:
  Decision evaluate(double t,const Pose& P,const Pose& Z,bool nominal,double approval){
    Decision d;
    if(nominal){last_regular_=t;q_.clear();return d;}
    const double age=t-std::max(last_regular_,approval);
    const double pos=(P.translation()-Z.translation()).norm();
    const double rot=Eigen::AngleAxisd(P.linear().transpose()*Z.linear()).angle();
    if(age<30.||pos<=.75||pos>8.||rot>.15||!P.matrix().allFinite()||!Z.matrix().allFinite()){
      q_.clear();return d;
    }
    if(!q_.empty()&&(t<=q_.back().t||t-q_.back().t>30.))q_.clear();
    q_.push_back({t,P,Z});while(q_.size()>3)q_.pop_front();
    d.witnesses=int(q_.size());if(q_.size()!=3)return d;
    d.consensus_pos=0.;d.consensus_rot=0.;
    for(size_t i=0;i<q_.size();++i)for(size_t j=i+1;j<q_.size();++j){
      const Pose moved=q_[i].Z*q_[i].P.inverse()*q_[j].P;
      d.consensus_pos=std::max(d.consensus_pos,(moved.translation()-q_[j].Z.translation()).norm());
      d.consensus_rot=std::max(d.consensus_rot,Eigen::AngleAxisd(moved.linear().transpose()*q_[j].Z.linear()).angle());
    }
    d.recovery=d.consensus_pos<=.35&&d.consensus_rot<=.05;
    return d;
  }
};
}
