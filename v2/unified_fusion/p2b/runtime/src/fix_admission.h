#pragma once
#include <Eigen/Eigenvalues>
#include <cmath>

namespace unified_fusion {
enum class FixAdmission { Accept, InvalidCoordinatesOrStatus, UnknownOrNonfiniteCovariance, CovarianceBoundOrNonpositive, StrictPostLock };
// Reproduce the frozen valid-status/covariance path exactly. It does not infer RTK fix type.
inline FixAdmission covarianceFix(int status,double latitude,double longitude,double altitude,bool covariance_known,
                                  Eigen::Matrix3d covariance,bool locked,bool strict) {
  if(status<0 || !std::isfinite(latitude)||!std::isfinite(longitude)||!std::isfinite(altitude)
     ||std::abs(latitude)>90.||std::abs(longitude)>180.)
    return FixAdmission::InvalidCoordinatesOrStatus;
  if(!covariance_known || !covariance.allFinite()) return FixAdmission::UnknownOrNonfiniteCovariance;
  covariance=(.5*(covariance+covariance.transpose())).eval();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
  if(eig.info()!=Eigen::Success || eig.eigenvalues().minCoeff()<=0.
     ||covariance(0,0)>25.||covariance(1,1)>25.||covariance(2,2)>100.)
    return FixAdmission::CovarianceBoundOrNonpositive;
  if(locked && strict && (covariance(0,0)>.25||covariance(1,1)>.25||covariance(2,2)>1.))
    return FixAdmission::StrictPostLock;
  return FixAdmission::Accept;
}
// The standalone path accepts known symmetric SPD covariance without the OEM7
// RTK-scale cap. Large uncertainty remains explicit through weighting/noise.
inline FixAdmission standaloneFix(int status,double latitude,double longitude,double altitude,bool known,const Eigen::Matrix3d& C){
  if(status<0||!std::isfinite(latitude)||!std::isfinite(longitude)||!std::isfinite(altitude)||std::abs(latitude)>90.||std::abs(longitude)>180.)return FixAdmission::InvalidCoordinatesOrStatus;
  if(!known||!C.allFinite()||!C.isApprox(C.transpose()))return FixAdmission::UnknownOrNonfiniteCovariance;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(C);
  if(eig.info()!=Eigen::Success||eig.eigenvalues().minCoeff()<=0.)return FixAdmission::CovarianceBoundOrNonpositive;
  return FixAdmission::Accept;
}
}
