#!/usr/bin/env python3
"""Pinned-source, observational-only instrumentation for actual factor association/buffer outcomes."""
import sys
from pathlib import Path
p=Path(sys.argv[1])/'holistic_fusion/include/holistic_fusion/core/GraphManager.inl'
s=p.read_text()
a='''  if (!getUnaryFactorGeneralKey(closestGeneralKey, closestGeneralKeyTime, unaryMeasurement)) {
    return;
  }'''
b='''  if (!getUnaryFactorGeneralKey(closestGeneralKey, closestGeneralKeyTime, unaryMeasurement)) {
    std::fprintf(stderr, "HF_DIAG_FACTOR,%s,%.9f,association_rejected,nan,nan\\n",
                 unaryMeasurement.measurementName().c_str(), unaryMeasurement.timeK());
    return;
  }'''
assert s.count(a)==1, 'Unexpected HF source, refusing to patch'
s=s.replace(a,b)
a='''    // If successful
    if (success) {
      // B. Write to timestamp map for fixed lag smoother if newer than existing'''
b='''    // Diagnostic: a successful return means the expression was buffered, not necessarily optimized.
    std::fprintf(stderr, "HF_DIAG_FACTOR,%s,%.9f,%s,%.9f,%.9f\\n",
                 unaryMeasurement.measurementName().c_str(), unaryMeasurement.timeK(),
                 success ? "buffered" : "buffer_rejected", closestGeneralKeyTime,
                 closestGeneralKeyTime - unaryMeasurement.timeK());
    // If successful
    if (success) {
      // B. Write to timestamp map for fixed lag smoother if newer than existing'''
assert s.count(a)==1, 'Unexpected HF buffer implementation, refusing to patch'
s=s.replace(a,b)
s='#include <cstdio>\n'+s
p.write_text(s)
