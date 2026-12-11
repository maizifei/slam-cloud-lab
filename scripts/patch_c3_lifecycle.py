#!/usr/bin/env python3
"""Run11-C3: observational diagnostics only, for pinned HF/GTSAM.
Apply after instrument_hf.py and patch_alignment.py. No estimator mutation.
"""
from pathlib import Path
import sys
root=Path(sys.argv[1])/'holistic_fusion'
def edit(p,a,b):
 s=p.read_text()
 assert s.count(a)==1,(str(p),a[:140],s.count(a))
 p.write_text(s.replace(a,b))
p=root/'include/holistic_fusion/core/GraphManager.inl'
edit(p,'''    // If successful
    if (success) {
      // B. Write to timestamp map''','''    // If successful
    if (success) {
      // C3: actual expression keys, not inferred from timestamps.
      if (unaryMeasurement.measurementName() == "GNSS_fixed" || unaryMeasurement.measurementName() == "LioAbsolute") {
        gtsam::Key xkey = 0, rkey = 0;
        int nx = 0, nr = 0;
        for (const auto& k : unaryExpressionFactorPtr->keys()) {
          const char symbol = gtsam::Symbol(k).chr();
          if (symbol == 'x') { xkey = k; ++nx; }
          if (symbol == 'r') { rkey = k; ++nr; }
        }
        std::fprintf(stderr, "HF_C3_FACTOR,%s,%.9f,%.9f,%llu,%llu,%d,%d\\n",
            unaryMeasurement.measurementName().c_str(), unaryMeasurement.timeK(), closestGeneralKeyTime,
            static_cast<unsigned long long>(xkey), static_cast<unsigned long long>(rkey), nx, nr);
      }
      // B. Write to timestamp map''')
p=root/'include/holistic_fusion/core/optimizer/OptimizerIsam2FixedLag.hpp'
edit(p,'// GTSAM\n#include <gtsam/linear/linearExceptions.h>','''#include <algorithm>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <gtsam/inference/Symbol.h>
// GTSAM
#include <gtsam/linear/linearExceptions.h>''')
edit(p,'''  bool update() override {
    fixedLagSmootherPtr_->update();''','''  bool update() override {
    // C3 matrix fixes additionalIterations=0. Make any deviation visible.
    std::fprintf(stderr, "HF_C3_UNTRACKED_UPDATE\\n");
    fixedLagSmootherPtr_->update();''')
edit(p,'''      fixedLagSmootherPtr_->update(newGraphFactors, newGraphValues, newGraphKeysTimeStampMap);
    }''','''      const auto c3Result = fixedLagSmootherPtr_->update(newGraphFactors, newGraphValues, newGraphKeysTimeStampMap);
      // Copy already exists in upstream HF for its exception recovery.
      // Read actual maps and GTSAM's Result, not a guessed lag boundary.
      recordC3Update_(fixedLagSmootherCopy.timestamps(), fixedLagSmootherPtr_->timestamps(),
                      newGraphKeysTimeStampMap, c3Result, newGraphFactors.size(), depth);
    }''')
# Every exception pathway is visible, including recursive retries that subsequently succeed.
for cls,name in [('std::out_of_range','outOfRangeException'),('gtsam::ValuesKeyDoesNotExist','valuesKeyDoesNotExistException'),('gtsam::ValuesKeyAlreadyExists','valuesKeyAlreadyExistsException'),('std::runtime_error','runtimeError'),('gtsam::IndeterminateSystemException','indeterminantLinearSystemException')]:
 a=f'catch (const {cls}& {name}) {{'
 edit(p,a,a+f'\n      std::fprintf(stderr, "HF_C3_UPDATE_EXCEPTION,{cls},%d\\\\n", depth);'.replace('\\\\n','\\n'))
edit(p,''' private:
  // Optimizer itself''',''' private:
  // Only emitted on successful parameterized updates; one contiguous write per update.
  // Missing stamp = -1. All sensor timestamps in this experiment are positive.
  using StampMap = std::map<gtsam::Key, double>;
  unsigned long long c3UpdateId_ = 0;
  void recordC3Update_(const StampMap& before, const StampMap& after, const StampMap& input,
                       const gtsam::FixedLagSmoother::Result& result, size_t newFactors, int depth) {
    const auto id = ++c3UpdateId_;
    const double lag = fixedLagSmootherPtr_->smootherLag();
    auto stamp = [](const StampMap& m, gtsam::Key k) {
      const auto it = m.find(k); return it == m.end() ? -1.0 : it->second;
    };
    auto latest = [](const StampMap& m) {
      double t = -1.; for (const auto& kv : m) t = std::max(t, kv.second); return t;
    };
    auto count = [](const StampMap& m, char symbol) {
      size_t n = 0; for (const auto& kv : m) if (gtsam::Symbol(kv.first).chr() == symbol) ++n; return n;
    };
    // Exact maximum of the timestamp map after applying the supplied replacements,
    // before GTSAM removes any keys. This is the clock used for cutoff.
    double effective = latest(input);
    for (const auto& kv : before)
      if (input.find(kv.first) == input.end()) effective = std::max(effective, kv.second);
    std::ostringstream out; out << std::setprecision(17);
    out << "HF_C3_UPDATE," << id << "," << lag << "," << latest(before) << "," << effective << ","
        << latest(after) << "," << effective-lag << "," << depth << "," << newFactors << ","
        << count(before,'x') << "," << count(after,'x') << "," << count(before,'r') << "," << count(after,'r') << ","
        << result.keysOfDeletedNodes.size() << "," << result.expiredPendingKeys.size() << ","
        << result.marginalFactorIndices.size() << "," << result.deletedFactorIndices.size() << "\\n";
    auto emit = [&](gtsam::Key key) {
      const char c = gtsam::Symbol(key).chr();
      if (c != 'x' && c != 'r') return;
      const double a = stamp(before,key), b = stamp(after,key), i = stamp(input,key);
      const bool marginalized = result.keysOfDeletedNodes.count(key)>0;
      const bool expired = result.expiredPendingKeys.count(key)>0;
      if (c == 'r' || a != b || i >= 0. || marginalized || expired)
        out << "HF_C3_KEY," << id << "," << static_cast<unsigned long long>(key) << ","
            << a << "," << b << "," << i << "," << int(marginalized) << "," << int(expired) << "\\n";
    };
    for (const auto& kv : before) emit(kv.first);
    for (const auto& kv : after) if (before.find(kv.first)==before.end()) emit(kv.first);
    for (const auto& kv : input)
      if (before.find(kv.first)==before.end() && after.find(kv.first)==after.end()) emit(kv.first);
    // One write avoids interleaving records from other graph callbacks.
    const auto payload = out.str();
    std::fputs(payload.c_str(), stderr);
  }
  // Optimizer itself''')
p=root/'src/lib/GraphManager.cpp'
edit(p,'#include <algorithm>','#include <algorithm>\n#include <cstdio>')
edit(p,'''          gtsam::Pose3 T_frame1_frame2_corrected = T_frame2_frame1_corrected.inverse();''','''          gtsam::Pose3 T_frame1_frame2_corrected = T_frame2_frame1_corrected.inverse();
          if (framePair.first == worldFrame_ && framePair.second == "lio_world") {
            const auto rpy = T_frame1_frame2_corrected.rotation().rpy();
            const auto tr = T_frame1_frame2_corrected.translation();
            const auto& C = T_frame1_frame2_covariance;
            // Covariance entries are in the *centered* key's tangent, as upstream.
            std::fprintf(stderr, "HF_C3_ALIGN,%.9f,%llu,%.9f,%.9f,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\\n",
                currentGraphStateKeyTime, static_cast<unsigned long long>(gtsamKey),
                framePairKeyMapIterator.second.getVariableCreationTime(), framePairKeyMapIterator.second.getTime(),
                framePairKeyMapIterator.second.getNumberStepsOptimized(),
                rpy(0),rpy(1),rpy(2),tr(0),tr(1),tr(2),C(0,0),C(1,1),C(2,2),
                C(3,3),C(4,4),C(5,5),C(2,3),C(2,4),C(2,5));
          }''')
