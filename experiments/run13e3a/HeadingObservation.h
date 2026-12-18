#pragma once
// Independent antenna baseline azimuth contract, not a course-over-ground estimator.
// Inputs must be source-audited: azimuth clockwise from true north, primary->secondary,
// sigma in deg (one standard deviation, not variance), length in m, GNSS sensor time.
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
namespace e3 {
constexpr double pi=3.14159265358979323846;
inline double rad(double d){return d*pi/180.;}
inline double wrap(double a){return std::remainder(a,2.*pi);}
struct Config {
  Eigen::Vector3d baseline_I;   // full 3D calibrated, ordered primary->secondary
  double length_tolerance_m, sigma_floor_deg, sigma_max_deg;
};
struct Input {
  double timestamp_s, azimuth_deg, sigma_deg, baseline_length_m;
  bool fixed_valid;              // solution-specific validity and quality already decoded
};
struct Observation {
  double timestamp_s, yaw_W_H_rad, sigma_rad;
  Eigen::Matrix3d R_I_H;
};
inline Eigen::Matrix3d headingFrame(const Eigen::Vector3d& b) {
  if(!b.allFinite() || b.norm()<1e-6)throw std::invalid_argument("invalid ordered baseline");
  const Eigen::Vector3d x=b.normalized();
  const Eigen::Vector3d hint=std::abs(x.z())<.9 ? Eigen::Vector3d::UnitZ():Eigen::Vector3d::UnitY();
  const Eigen::Vector3d y=hint.cross(x).normalized(),z=x.cross(y);
  Eigen::Matrix3d r;r.col(0)=x;r.col(1)=y;r.col(2)=z;return r;
}
inline std::optional<Observation> convert(const Config& c,const Input& o,
                                          const std::optional<double>& yaw_E_W) {
  // Caller supplies locked gravity-aligned E_W yaw; never infer it from the heading itself here.
  const auto R_I_H=headingFrame(c.baseline_I);
  if(!std::isfinite(c.length_tolerance_m)||c.length_tolerance_m<=0.||
     !std::isfinite(c.sigma_floor_deg)||c.sigma_floor_deg<=0.||
     !std::isfinite(c.sigma_max_deg)||c.sigma_max_deg<c.sigma_floor_deg)
    throw std::invalid_argument("invalid independent heading gate configuration");
  if(!yaw_E_W || !std::isfinite(*yaw_E_W) || !o.fixed_valid ||
     !std::isfinite(o.timestamp_s)||o.timestamp_s<=0. ||
     !std::isfinite(o.azimuth_deg)||o.azimuth_deg<0.||o.azimuth_deg>=360. ||
     !std::isfinite(o.sigma_deg)||o.sigma_deg<=0.||o.sigma_deg>c.sigma_max_deg ||
     !std::isfinite(o.baseline_length_m)||o.baseline_length_m<=0.||
     std::abs(o.baseline_length_m-c.baseline_I.norm())>c.length_tolerance_m)
    return std::nullopt;
  return Observation{o.timestamp_s,wrap(pi/2.-rad(o.azimuth_deg)-*yaw_E_W),
                    rad(std::max(c.sigma_floor_deg,o.sigma_deg)),R_I_H};
}
} // namespace e3
