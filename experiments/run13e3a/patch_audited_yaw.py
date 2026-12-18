#!/usr/bin/env python3
"""Append an isolated audited API using HF's native YawFactor, after E2B-R."""
from pathlib import Path
import sys
root=Path(sys.argv[1])/'holistic_fusion'
def edit(p,old,new):
    p=root/p;s=p.read_text()
    assert s.count(old)==1,(str(p),old,s.count(old))
    p.write_text(s.replace(old,new,1))
gm='src/lib/GraphManager.cpp'
edit(gm,'measurementName == "LioAbsolute" || measurementName == "GNSS_fixed"',
    'measurementName == "LioAbsolute" || measurementName == "GNSS_fixed" || measurementName == "GNSS_heading"')
edit('src/lib/TimeGraphKeyBuffer.cpp','callingName == "LioAbsolute" || callingName == "GNSS_fixed"',
    'callingName == "LioAbsolute" || callingName == "GNSS_fixed" || callingName == "GNSS_heading"')
hdr='include/holistic_fusion/core/GraphManager.h'
edit(hdr,'#include "holistic_fusion/measurements/UnaryMeasurementXD.h"',
    '#include "holistic_fusion/measurements/UnaryMeasurementXD.h"\n#include "holistic_fusion/measurements/UnaryMeasurementXDAbsolute.h"')
edit(hdr,'  // Unary Meta Method --> classic GTSAM Factors',
    '''  // E3: dedicated world-yaw path using native HF YawFactor and strict association.
  // Returns true only after insertion into the graph buffer.
  bool addAuditedGnssYawFactor(const UnaryMeasurementXDAbsolute<double, 1>& yaw_W_H,
                               const gtsam::Rot3& R_I_H);

  // Unary Meta Method --> classic GTSAM Factors''')
edit(hdr,'  std::mutex operateOnGraphDataMutex_;',
    '  std::mutex operateOnGraphDataMutex_;\n  double lastAuditedGnssYawTime_ = -1.;  // protected by graph-data mutex')
edit(gm,'#include <gtsam/navigation/CombinedImuFactor.h>',
    '#include <gtsam/navigation/CombinedImuFactor.h>\n#include "holistic_fusion/factors/non_expression/unaryYawFactor.h"')
marker='// Robust Aware Between factors ------------------------------------------------------------------------------------------------------'
edit(gm,marker,r'''// Independent heading: exact same 25ms association as delayed absolute pose/position.
// A separate API avoids changing the original classic-factor path or creating alignment keys.
bool GraphManager::addAuditedGnssYawFactor(const UnaryMeasurementXDAbsolute<double, 1>& obs,
                                         const gtsam::Rot3& R_I_H) {
  const double t=obs.timeK(), yaw=obs.unaryMeasurement(), sigma=obs.unaryMeasurementNoiseDensity()(0);
  const double maxSigma=obs.covarianceViolationThreshold(), huber=obs.robustNormConstant();
  gtsam::Key key=0;
  double keyTime=std::numeric_limits<double>::quiet_NaN();
  auto report=[&](const char* status) {
    std::fprintf(stderr, "HF_E3_YAW_FACTOR,%s,%.9f,%.9f,%.9f,%llu,%.17g,%.17g,%.17g\n",
                 status,t,keyTime,keyTime-t,static_cast<unsigned long long>(key),yaw,sigma,huber);
  };
  if (obs.measurementName()!="GNSS_heading" || obs.fixedFrameName()!=worldFrame_ ||
      obs.worldFrameName()!=worldFrame_ || !std::isfinite(t) || t<=0. ||
      !std::isfinite(yaw) || std::abs(yaw)>M_PI ||
      !std::isfinite(sigma) || sigma<=0. || !std::isfinite(maxSigma) ||
      maxSigma<=0. || sigma>maxSigma || !R_I_H.matrix().allFinite() ||
      obs.robustNormEnum()!=RobustNormEnum::Huber || !std::isfinite(huber) || huber<=0.) {
    report("invalid"); return false;
  }
  const std::lock_guard<std::mutex> lock(operateOnGraphDataMutex_);
  if (t<=lastAuditedGnssYawTime_) {report("nonmonotonic");return false;}
  if (!getUnaryFactorGeneralKey(key,keyTime,obs)) {report("association_rejected");return false;}
  const auto noise=gtsam::noiseModel::Isotropic::Sigma(1,sigma);
  const auto robust=gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(huber),noise);
  const YawFactor factor(gtsam::symbol_shorthand::X(key),yaw,robust,R_I_H);
  if (!addFactorToRtAndBatchGraph_<const YawFactor*>(&factor,t,"GNSS_heading")) {
    report("buffer_rejected");return false;
  }
  lastAuditedGnssYawTime_=t;
  report("buffered");
  return true;
}

'''+marker)
classic='include/holistic_fusion/interface/HolisticFusionClassic.h'
edit(classic,'  /// Binary Measurements',
    '''  // E3 opt-in, requires initialized graph and a validated independent baseline heading.
  bool addAuditedGnssYawMeasurement(const UnaryMeasurementXDAbsolute<double, 1>& yaw_W_H);

  /// Binary Measurements''')
edit('src/lib/HolisticFusionClassic.cpp',
     'void HolisticFusionClassic::addUnaryRollAbsoluteMeasurement(',
     '''bool HolisticFusionClassic::addAuditedGnssYawMeasurement(const UnaryMeasurementXDAbsolute<double, 1>& obs) {
  if (!initedGraphFlag_ || obs.fixedFrameName()!=staticTransformsPtr_->getWorldFrame() ||
      obs.worldFrameName()!=staticTransformsPtr_->getWorldFrame()) return false;
  const auto R_I_H=gtsam::Rot3(staticTransformsPtr_->rv_T_frame1_frame2(
      staticTransformsPtr_->getImuFrame(),obs.sensorFrameName()).rotation());
  if (!graphMgrPtr_->addAuditedGnssYawFactor(obs,R_I_H)) return false;
  const std::lock_guard<std::mutex> lock(optimizeGraphMutex_);
  optimizeGraphFlag_=true;
  return true;
}

void HolisticFusionClassic::addUnaryRollAbsoluteMeasurement(''')
