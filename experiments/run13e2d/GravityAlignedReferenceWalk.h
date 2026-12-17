#pragma once
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <cmath>
#include <stdexcept>

namespace holistic_fusion {
// BetweenFactor<Pose3> residual Log(D^-1 * X_i^-1 * X_j).
// At X_j = X_i*D the residual tangent is the nominal new reference frame.
// Freeze the gravity axis at factor creation. World is gravity aligned.
inline gtsam::Matrix6 gravityAlignedWalkCovariance(
    const gtsam::Pose3& oldBelief, const gtsam::Pose3& displacement,
    const gtsam::Vector6& sigmas) {
  if (!sigmas.allFinite() || sigmas.minCoeff() <= 0. ||
      std::abs(sigmas(0)-sigmas(1)) > 1e-12)
    throw std::invalid_argument("E2D requires finite positive sigmas and isotropic tilt");
  const Eigen::Matrix3d R = (oldBelief*displacement).rotation().matrix();
  Eigen::Vector3d u = R.transpose()*Eigen::Vector3d::UnitZ();
  if (!u.allFinite() || std::abs(u.norm()-1.) > 1e-8)
    throw std::invalid_argument("E2D invalid nominal rotation");
  u.normalize();
  const Eigen::Matrix3d P = u*u.transpose();
  gtsam::Matrix6 C = gtsam::Matrix6::Zero();
  C.topLeftCorner<3,3>() = sigmas(0)*sigmas(0)*(Eigen::Matrix3d::Identity()-P)
                            + sigmas(2)*sigmas(2)*P;
  C.bottomRightCorner<3,3>() = sigmas.tail<3>().array().square().matrix().asDiagonal();
  return C;
}
inline gtsam::SharedNoiseModel referenceWalkNoise(
    bool gravityAligned, const gtsam::Pose3& oldBelief,
    const gtsam::Pose3& displacement, const gtsam::Vector6& sigmas) {
  if (!gravityAligned) return gtsam::noiseModel::Diagonal::Sigmas(sigmas);
  // Disable smart diagonal simplification: retain the full covariance even
  // when the nominal axes are nearly aligned.
  return gtsam::noiseModel::Gaussian::Covariance(
      gravityAlignedWalkCovariance(oldBelief, displacement, sigmas), false);
}
} // namespace holistic_fusion
