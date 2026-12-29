#pragma once
// Experimental Construction-specific source contract. No survey/control points.
// Existing C2 WorldBindings and RecordedAnchor are the only map gauge owner.
#include "recorded_anchor.h"
#include <Eigen/Eigenvalues>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <string>

namespace unified_fusion::map1c3b {
using namespace unified_fusion::map1;
constexpr const char* georef_id="692019aeb870a8aed4372943174fa3f378df0867d2ce796fb0e893d64cd27056";
constexpr const char* gnss_tape_id="b4e0d352efdb0758ec68e91e022898cd0520ded2d2be96ac6e99d22013ae72a9";
constexpr const char* datum="WGS84 ellipsoid, fixed Seq1 tangent plane";
constexpr double pi=3.14159265358979323846;
constexpr double delay=.08, support=.50, continuity=.25, step=2.;
constexpr size_t capacity=20;
constexpr int recovery=3;
enum class Mode {Off, Joint, AnchorOnly};
inline Mode select(const std::string& mode,bool gnss,bool map,bool fixture,bool recorded) {
  if(mode=="off"){
    if((fixture&&recorded)||map!=(fixture||recorded)||(map&&gnss))
      throw std::invalid_argument("Map-1-C2 requires one explicit map mode and GNSS disabled");
    return Mode::Off;
  }
  if(!gnss||fixture)throw std::invalid_argument("C3 requires GNSS and forbids synthetic map fixture");
  if(mode=="joint"&&map&&recorded)return Mode::Joint;
  if(mode=="anchor_only"&&!map&&!recorded)return Mode::AnchorOnly;
  throw std::invalid_argument("C3 invalid explicit joint/anchor-only source flags");
}
inline void verifyReceipt(const std::string& g,const std::string& t) {
  if(g!=georef_id||t!=gnss_tape_id)throw std::invalid_argument("C3 physical georef or GNSS tape receipt mismatch");
}
inline bool active(Mode m){return m!=Mode::Off;}
inline Vec origin(){return Vec(48.863295577,9.326655249,342.766);}
inline Vec antenna(){return Vec(.023,-.023,.090);}
inline Vec base(){return Vec(-.073,-.023,-.172);}
inline Mat covarianceENU(){return Vec(.04,.04,.09).asDiagonal();}
inline Pose physicalMapToENU(){
  Pose t=Pose::Identity();
  t.linear()<<0.9691602960528741,0.24643116798551662,0.,
             -0.2464311679855165,0.969160296052874,0.,0.,0.,1.;
  t.translation()<<0.0049001498782148545,0.005766018884164836,-0.07345518047910705;
  validatePose(t);
  return t;
}
inline Certificate certificate(){
  return {georef_id,"enu_from_map","hf_world",map1c2m::asset,datum,
          {"seq1-fixed-fit:1764589612600000000-1764589778400000000"},
          {"seq1-fixed-heldout:1764590331300000000-1764590352300000000"},true,true};
}
inline Vec ecef(const Vec& lla){
  if(!lla.allFinite()||std::abs(lla.x())>90.||std::abs(lla.y())>180.||std::abs(lla.z())>100000.)
    throw std::invalid_argument("C3 invalid geodetic coordinate");
  const double p=lla.x()*pi/180.,l=lla.y()*pi/180.,h=lla.z(),e2=6.6943799901413165e-3;
  const double n=6378137./std::sqrt(1-e2*std::sin(p)*std::sin(p));
  return Vec((n+h)*std::cos(p)*std::cos(l),(n+h)*std::cos(p)*std::sin(l),(n*(1-e2)+h)*std::sin(p));
}
inline Vec fixedENU(const Vec& lla){
  const Vec o=origin();const double p=o.x()*pi/180.,l=o.y()*pi/180.;
  Mat r;r<<-std::sin(l),std::cos(l),0.,-std::sin(p)*std::cos(l),-std::sin(p)*std::sin(l),std::cos(p),
          std::cos(p)*std::cos(l),std::cos(p)*std::sin(l),std::sin(p);
  return r*(ecef(lla)-ecef(o));
}
inline void deriveOnce(WorldBindings& b){b.deriveENU(physicalMapToENU(),certificate());}
inline Vec conservativeSigma(const WorldBindings& b,const Mat& c){
  const Mat w=b.gnssCovarianceInWorld(c);
  const Vec d=w.diagonal()+(w-w.diagonal().asDiagonal().toDenseMatrix()).cwiseAbs().rowwise().sum();
  if(!d.allFinite()||d.minCoeff()<=0.)throw std::invalid_argument("C3 invalid rotated covariance");
  return d.cwiseSqrt();
}
struct FixRow{int64_t ns;Vec e;Mat covariance;};
enum class Offer {Queued, Recovery, Invalid, Epoch, OutsideSupport, Duplicate, Full};
inline const char* reason(Offer r){
  switch(r){case Offer::Queued:return "queue";case Offer::Recovery:return "recovery_wait";
    case Offer::Invalid:return "invalid_frame_status_pose_covariance";case Offer::Epoch:return "before_approval";
    case Offer::OutsideSupport:return "outside_support";case Offer::Duplicate:return "nonmonotonic";
    case Offer::Full:return "queue_full";}
  return "invalid";
}
enum class Next{Empty,Wait,Ready,Expired};
class FixQueue {
 public:
  Offer offer(int64_t ns,double state,const Vec& lla,const Mat& c,bool eligible){
    if(!eligible||!c.allFinite()||(c-covarianceENU()).cwiseAbs().maxCoeff()>1e-10)return Offer::Invalid;
    if(ns<=map1c2m::approval_ns)return Offer::Epoch;
    const double t=map1c2m::seconds(ns);
    if(!std::isfinite(state)||std::abs(t-state)>support)return Offer::OutsideSupport;
    Vec e;try{e=fixedENU(lla);}catch(const std::invalid_argument&){return Offer::Invalid;}
    if(ns<=last_)return Offer::Duplicate;
    const bool contiguous=last_>0&&(ns-last_)*1e-9<=continuity&&(e-last_e_).norm()<step;
    consecutive_=contiguous?consecutive_+1:1;last_=ns;last_e_=e;
    if(consecutive_<recovery)return Offer::Recovery;
    if(q_.size()>=capacity)return Offer::Full;
    q_.push_back({ns,e,c});return Offer::Queued;
  }
  Next next(double state,bool bound)const{
    if(q_.empty())return Next::Empty;
    if(!std::isfinite(state))return Next::Wait;
    const double age=state-map1c2m::seconds(q_.front().ns);
    if(age>support)return Next::Expired;
    if(!bound||age+1e-7<delay)return Next::Wait;
    return Next::Ready;
  }
  const FixRow& front()const{return q_.front();}
  FixRow pop(){auto x=q_.front();q_.pop_front();return x;}
  size_t size()const{return q_.size();}
 private:
  int64_t last_=-1;
  Vec last_e_=Vec::Zero();
  int consecutive_=0;
  std::deque<FixRow> q_;
};
}
