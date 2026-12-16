"""Pinned HF experimental patch: preserve old 25ms absolute-association budget at 50Hz.
Only the two delayed adapter observation names get the strict path; no unvalidated
future-key fallback. Key lookup under lock; handle boundary iterators explicitly.
"""
import sys
from pathlib import Path
root=Path(sys.argv[1])
p=root/'holistic_fusion/src/lib/GraphManager.cpp'
s=p.read_text()
anchor='bool GraphManager::getUnaryFactorGeneralKey(gtsam::Key& returnedKey, double& returnedGraphTime, const UnaryMeasurement& unaryMeasurement) {'
assert s.count(anchor)==1
branch=r'''
  // E2B-R: independent absolute observation budget (original 25ms policy).
  // The adapter delays these observations in sensor time. Require a real key.
  const auto& measurementName = unaryMeasurement.measurementName();
  if (measurementName == "LioAbsolute" || measurementName == "GNSS_fixed") {
    constexpr double absoluteAssociationLimitS = 0.025;
    const double t = unaryMeasurement.timeK();
    returnedGraphTime = std::numeric_limits<double>::quiet_NaN();
    returnedKey = 0;
    const bool found = std::isfinite(t) &&
        t <= propagatedImuSampleTime_ &&
        timeToKeyBufferPtr_->getClosestKeyAndTimestamp(
            returnedGraphTime, returnedKey, measurementName, absoluteAssociationLimitS, t);
    const double delta = returnedGraphTime - t;
    const bool accepted = found && std::isfinite(delta) &&
        std::abs(delta) <= absoluteAssociationLimitS;
    std::fprintf(stderr, "HF_E2BR_ASSOC,%s,%.9f,%.9f,%.9f,%.9f,%d\n",
                 measurementName.c_str(), t, returnedGraphTime, delta,
                 absoluteAssociationLimitS, int(accepted));
    return accepted;
  }
'''
s=s.replace(anchor,anchor+branch)
s=s.replace('#include <cmath>','#include <cmath>\n#include <cstdio>\n#include <limits>',1)
p.write_text(s)
p=root/'holistic_fusion/src/lib/TimeGraphKeyBuffer.cpp'
s=p.read_text()
old='''  }

  // If Key buffer is too large, remove first element
  if (timeToKeyBuffer_.size() > bufferLength_) {
    timeToKeyBuffer_.erase(timeToKeyBuffer_.begin());
    keyToTimeBuffer_.erase(keyToTimeBuffer_.begin());
  }
}'''
new='''    // Eviction must share the same lock as association lookup.
    if (timeToKeyBuffer_.size() > bufferLength_) {
      const auto oldestKey = timeToKeyBuffer_.begin()->second;
      keyToTimeBuffer_.erase(oldestKey);
      timeToKeyBuffer_.erase(timeToKeyBuffer_.begin());
    }
  }
}'''
assert s.count(old)==1
s=s.replace(old,new)
anchor='''                                                   const double maxSearchDeviation, const double tK) {'''
assert s.count(anchor)==1
branch=r'''
  // E2B-R: only delayed adapter observations use this fully locked nearest-key path.
  // Preserve the original tie break toward the later state.
  if (callingName == "LioAbsolute" || callingName == "GNSS_fixed") {
    const std::lock_guard<std::mutex> lock(writeInBufferMutex_);
    if (timeToKeyBuffer_.empty() || !std::isfinite(tK) ||
        !std::isfinite(maxSearchDeviation) || maxSearchDeviation < 0.0) return false;
    auto upper = timeToKeyBuffer_.upper_bound(tK);
    auto closest = upper;
    if (upper == timeToKeyBuffer_.end()) {
      closest = std::prev(upper);
    } else if (upper != timeToKeyBuffer_.begin()) {
      const auto lower = std::prev(upper);
      if (std::abs(tK-lower->first) < std::abs(upper->first-tK)) closest = lower;
    }
    tInGraph = closest->first;
    key = closest->second;
    return std::isfinite(tInGraph) && std::abs(tInGraph-tK) <= maxSearchDeviation;
  }
'''
s=s.replace(anchor,anchor+branch).replace('// Workspace','// C++\n#include <cmath>\n#include <iterator>\n\n// Workspace',1)
p.write_text(s)
