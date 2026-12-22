"""Isolated pinned HF instrumentation: strict absolute-map association; no GNSS changes."""
import sys
from pathlib import Path
root=Path(sys.argv[1])/'holistic_fusion'
def edit(p,old,new):
    p=root/p;s=p.read_text()
    if s.count(old)!=1:raise RuntimeError(f'patch anchor {p}: {s.count(old)}')
    p.write_text(s.replace(old,new,1))
# Apply only after frozen strict association and diagnostic instrumentation.
for p,variable in [('src/lib/GraphManager.cpp','measurementName'),('src/lib/TimeGraphKeyBuffer.cpp','callingName')]:
    old=f'{variable} == "LioAbsolute" || {variable} == "GNSS_fixed"'
    edit(p,old,old+f' || {variable} == "MapAbsolute"')
p='include/holistic_fusion/core/GraphManager.inl'
edit(p,'    // If successful\n    if (success) {','''    if (unaryMeasurement.measurementName() == "MapAbsolute") {
      std::fprintf(stderr, "HF_C0B_MAP,%s,%.9f,%.9f,%zu,%d\\n",
          success ? "buffered" : "buffer_rejected", unaryMeasurement.timeK(),
          closestGeneralKeyTime, unaryExpressionFactorPtr->keys().size(),
          int(unaryExpressionFactorPtr->keys().size()==1 &&
              unaryExpressionFactorPtr->keys().front()==gtsam::symbol_shorthand::X(closestGeneralKey)));
    }
    // If successful
    if (success) {''')
# Report actual optimizer calls, not only callback/submitted counts.
edit('src/lib/GraphManager.cpp','  // Return if optimization failed\n','''  if (newRtGraphFactors.size()>0) {
    std::fprintf(stderr, "HF_C0B_UPDATE,%.9f,%zu,%d\\n",currentGraphStateKeyTime,newRtGraphFactors.size(),int(successfulOptimizationFlag));
  }
  // Return if optimization failed
''')
