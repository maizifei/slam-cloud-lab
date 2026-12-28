#pragma once
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <utility>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <set>

namespace unified_fusion::map1 {
using Pose=Eigen::Isometry3d;
using Vec=Eigen::Vector3d;
using Mat=Eigen::Matrix3d;

struct SourceFlags {
  bool gnss=true;
  bool map=false;
  // Map-1A is an endpoint/registration contract. No inert "enabled" map path.
  void requireExecutable() const {
    if(map) throw std::invalid_argument("Map-1A: live map source not implemented; keep adapter.enable_map=false");
  }
};

inline void validatePose(const Pose& t) {
  if(!t.matrix().allFinite() || (t.linear().transpose()*t.linear()-Mat::Identity()).norm()>1e-8 ||
      std::abs(t.linear().determinant()-1.)>1e-8 ||
      (t.matrix().row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-10)
    throw std::invalid_argument("invalid rigid transform");
}
struct Certificate {
  std::string id, target, world, asset, datum;
  std::set<std::string> fit, validation;
  bool verified=false, full_se3=false;
  void check(const std::string& expected_target,const std::string& expected_world) const {
    if(!verified || !full_se3 || id.empty() || target!=expected_target ||
       world!=expected_world || asset.empty() || datum.empty() || fit.empty() || validation.empty() ||
       fit.count("") || validation.count(""))
      throw std::invalid_argument("unverified or incomplete binding certificate");
    for(const auto& x:fit) if(validation.count(x))
      throw std::invalid_argument("registration and validation observations overlap");
  }
};
struct Binding {
  Pose T_FW;
  Certificate certificate;
};
// T_AB maps coordinates in B to A. World W is fixed for the lifetime of this
// object. Bindings are write-once; an incompatible source requires an explicit
// conflict decision outside this contract, not reset or silent re-registration.
class WorldBindings {
 public:
  explicit WorldBindings(std::string world):world_(std::move(world)) {
    if(world_.empty())throw std::invalid_argument("empty immutable world id");
  }
  void anchorMap(const Pose& Z_MI,const Pose& T_WI,const Certificate& c) {
    if(map_ || enu_)throw std::logic_error("first anchor already exists; verify cross registration");
    validatePose(Z_MI);validatePose(T_WI);c.check("map",world_);
    map_=Binding{Z_MI*T_WI.inverse(),c};
  }
  void anchorENU(const Pose& T_EW,const Certificate& c) {
    if(map_ || enu_)throw std::logic_error("first anchor already exists; verify cross registration");
    validatePose(T_EW);c.check("enu",world_);enu_=Binding{T_EW,c};
  }
  // A fully independently verified T_EM is the only way to derive the
  // other binding in this phase. No observation-based online retuning.
  void deriveENU(const Pose& T_EM,const Certificate& c) {
    if(!map_ || enu_)throw std::logic_error("requires map-first, ENU unbound");
    validatePose(T_EM);c.check("enu_from_map",world_);
    if(c.asset!=map_->certificate.asset)throw std::invalid_argument("map asset mismatch");
    enu_=Binding{T_EM*map_->T_FW,c};
  }
  void deriveMap(const Pose& T_EM,const Certificate& c) {
    if(!enu_ || map_)throw std::logic_error("requires ENU-first, map unbound");
    validatePose(T_EM);c.check("map_from_enu",world_);
    if(c.datum!=enu_->certificate.datum)throw std::invalid_argument("ENU datum mismatch");
    map_=Binding{T_EM.inverse()*enu_->T_FW,c};
  }
  const std::optional<Binding>& map() const{return map_;}
  const std::optional<Binding>& enu() const{return enu_;}
  Pose mapObservationInWorld(const Pose& Z_MI) const {
    if(!map_)throw std::logic_error("map unbound");
    validatePose(Z_MI);return map_->T_FW.inverse()*Z_MI;
  }
  Vec antennaObservationInWorld(const Vec& p_EA) const {
    if(!enu_ || !p_EA.allFinite())throw std::logic_error("ENU unbound or invalid antenna observation");
    return enu_->T_FW.inverse()*p_EA;
  }
  Mat gnssCovarianceInWorld(const Mat& covariance) const {
    if(!enu_ || !covariance.allFinite() ||
       (covariance-covariance.transpose()).norm()>1e-10)
      throw std::invalid_argument("ENU unbound or nonfinite/asymmetric covariance");
    Eigen::LLT<Mat> llt(covariance);
    if(llt.info()!=Eigen::Success)throw std::invalid_argument("invalid SPD covariance");
    const Mat R=enu_->T_FW.linear();return R.transpose()*covariance*R;
  }
  static Vec predictedAntenna(const Pose& T_WI,const Vec& l_IA) {
    validatePose(T_WI);if(!l_IA.allFinite())throw std::invalid_argument("invalid lever");
    return T_WI*l_IA;
  }
  static Pose globalToOdom(const Binding& frame,const Pose& T_WI,const Pose& T_IB,const Pose& T_OB) {
    validatePose(frame.T_FW);validatePose(T_WI);validatePose(T_IB);validatePose(T_OB);
    return frame.T_FW*T_WI*T_IB*T_OB.inverse();
  }
 private:
  const std::string world_;
  std::optional<Binding> map_,enu_;
};
}
