#!/usr/bin/env python3
"""Pinned HF experiment patch: per-measurement hold and one-shot soft tilt regularizer."""
from pathlib import Path
import sys
root=Path(sys.argv[1])/'holistic_fusion/include/holistic_fusion'
def edit(p,old,new):
    s=p.read_text()
    assert s.count(old)==1,(p,old)
    p.write_text(s.replace(old,new))
p=root/'measurements/UnaryMeasurementAbsolute.h'
edit(p,'  // Getters\n','''  // Optional experimental policy, copied with this measurement by HF.
  bool holdReferenceKeyframe = false;
  bool forceReferenceKeyframe = false;  // one-shot experiment; default off
  double referenceAlignmentPhaseShiftS = 0.0; // diagnostic shift of only r5->r6 period
  std::optional<Eigen::Matrix3d> referenceTiltTarget;
  double referenceTiltSigma = 0.005;
  // Getters
''')
p=root/'factors/gmsf_expression/GmsfUnaryExpressionAbsolut.h'
edit(p,'#include <mutex>','#include <mutex>\n#include <cstdio>')
edit(p,'if (this->measuresPosition() && keyframeAge > createReferenceAlignmentKeyframeEveryNSeconds_) {',
       '''const bool forceBoundaryKeyframe = gmsfUnaryAbsoluteMeasurementPtr_->forceReferenceKeyframe &&
                                       !newGraphKeyAddedFlag && keyframeAge > 0.0;
    // One-time phase shift after startup (Seq2 r5->r6); all other intervals unchanged.
    const double phaseShift = (gmsfUnaryAbsoluteMeasurementPtr_->fixedFrameName() == "lio_world" &&
                               gtsam::Symbol(oldGtsamKey).chr() == 'r' && gtsam::Symbol(oldGtsamKey).index() == 5)
                                  ? gmsfUnaryAbsoluteMeasurementPtr_->referenceAlignmentPhaseShiftS : 0.0;
    if (this->measuresPosition() &&
        (forceBoundaryKeyframe || (!gmsfUnaryAbsoluteMeasurementPtr_->holdReferenceKeyframe &&
                                  keyframeAge > createReferenceAlignmentKeyframeEveryNSeconds_ + phaseShift))) {''')
edit(p,'    // F: Initial values and priors if needed -----------------------------------------------------',
'''    // A single experimental regularizer at an outage transition, with loose yaw and translation.
    // Pose3 local rotation tangent yaw direction is R^T e_z, NOT necessarily its third coordinate.
    const auto& tilt = gmsfUnaryAbsoluteMeasurementPtr_->referenceTiltTarget;
    if (tilt && this->measuresPosition()) {
      const gtsam::Pose3 belief = newGraphKeyAddedFlag ? T_W_fixedFrame_initial : T_W_fixedFrameOld_belief;
      const Eigen::Matrix3d R = *tilt;
      const double targetYaw = std::atan2(R(1,0), R(0,0));
      const double currentYaw = belief.rotation().yaw();
      const Eigen::Matrix3d targetR =
          Eigen::AngleAxisd(currentYaw-targetYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()*R;
      const Eigen::Vector3d z = targetR.transpose()*Eigen::Vector3d::UnitZ();
      const double s = gmsfUnaryAbsoluteMeasurementPtr_->referenceTiltSigma;
      Eigen::Matrix<double,6,6> C = Eigen::Matrix<double,6,6>::Zero();
      C.topLeftCorner<3,3>() = s*s*(Eigen::Matrix3d::Identity()-z*z.transpose()) + z*z.transpose();
      C.bottomRightCorner<3,3>() = 10000.*Eigen::Matrix3d::Identity();
      this->newOnlinePosePriorFactors_.emplace_back(graphKey.key(),
          gtsam::Pose3(gtsam::Rot3(targetR), belief.translation()), gtsam::noiseModel::Gaussian::Covariance(C));
      std::fprintf(stderr, "HF_TILT_PRIOR,%.9f,%llu,%.9f\\n",
          gmsfUnaryAbsoluteMeasurementPtr_->timeK(), static_cast<unsigned long long>(graphKey.key()), s);
    }
    // F: Initial values and priors if needed -----------------------------------------------------''')

edit(p,'  }\n\n  // ii).B Adding Landmark State in Dynamic Memory',
'''    if (introducedNewKeyframeDisplacement) {
      const auto delta = T_fixedFrameOld_fixedFrame.translation();
      std::fprintf(stderr, "HF_ALIGN_KEY,%s,%.9f,%llu,%llu,%.9f,%d,%d,%d,%.9f,%.9f,%.9f\\n",
          gmsfUnaryAbsoluteMeasurementPtr_->fixedFrameName().c_str(),
          gmsfUnaryAbsoluteMeasurementPtr_->timeK(),
          static_cast<unsigned long long>(oldGtsamKey),
          static_cast<unsigned long long>(graphKey.key()), keyframeAge,
          static_cast<int>(forceBoundaryKeyframe),
          static_cast<int>(gmsfUnaryAbsoluteMeasurementPtr_->holdReferenceKeyframe),
          static_cast<int>(oldVariableWasActive), delta.x(), delta.y(), delta.z());
      if (phaseShift != 0.0) {
        std::fprintf(stderr, "HF_ALIGN_PHASE,%.9f,%llu,%llu,%.9f,%.9f\\n",
            gmsfUnaryAbsoluteMeasurementPtr_->timeK(),
            static_cast<unsigned long long>(oldGtsamKey), static_cast<unsigned long long>(graphKey.key()),
            phaseShift, createReferenceAlignmentKeyframeEveryNSeconds_ + phaseShift);
      }
    }
  }

  // ii).B Adding Landmark State in Dynamic Memory''')
