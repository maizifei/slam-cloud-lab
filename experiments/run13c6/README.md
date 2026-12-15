# Run13-C6 — frozen held-out Campus06 validation

## Decision from Run13-C5

C5 completed both selected development sequences (Actions run 49471626809);
both artifacts passed ZIP SHA-256 verification. On common conditional ENU antenna
reference epochs, Campus03 R3/R4/R5 3D RMSE = 0.479/0.449/0.451 m, Z RMSE =
0.143/0.123/0.124 m, peak world adjacent step = 0.196/0.148/0.139 m.
Campus07: 3D RMSE = 2.890/2.053/1.825 m, Z = 0.399/0.571/0.587 m, and peak
world adjacent step = 3.114/1.762/1.378 m. The quality gate delayed first
submission by 2 s after typical natural returns, used sigma scale 3 then 2,
and removed 12/16 recovery-window submissions on 03/07. C5 does not establish
false-fix detection; the reference is conditional and the gate rejected no
samples specifically for NIS/bridge failure. Campus07 R4/R5 have poorer outage
vertical RMS than R3; freeze both as candidates, retain R3 and R0 as controls.

## Predeclared held-out sequence

Campus06 (06_1128_outdoor_campus), independently selected from the original
C1 inventory (run 49437366387 / artifact 16830839004) solely because it is the
remaining eligible full-size Campus recording not used for C3-C5 replay.
C1 estimates 7,539,597,116 bytes raw, 4,839,730,321 bytes compressed,
321 valid Q1 fixes and 17 s longest bounded gap within its provisional audit
window. Actual ROS bag and causal matched RTK length govern evaluation;
these sidecar counts are not actual experiment results.

## Frozen protocol

- R0: tilt_hold_c1; R1: tilt_walk; R2: baseline; R3: hold;
  R4: hold_recovery_c5_legacy; R5: hold_recovery_c5_hybrid.
- Same pinned sources, existing ROS2 Jazzy build cache, 1 Hz quality adapter,
  rate=1, baseline Super-LIO gravity variant, no new algorithm thresholds.
- Same complete bag and dataset-specific documented physical extrinsics across
  all variants; decide decoder exclusively from ROS1 topic/type metadata
  (validated CustomMsg or native PC2, then original converter audits).
- Verify source manifest, exact ZIP central directory, sidecar hashes,
  raw bag/UBX CRC/SHA, GPST-UTC and covariance, sensor format, converted
  coverage, disk reserve; raw is removed only after successful conversion.
- Single runner, one bag copy (not six), sequential replays, 12 GiB free-space
  floor, full timestamps, evidence only. No raw dataset uploaded.
- Reuse C5 paired evaluation scripts, but infer the reference's conditional
  ENU translation from first 30 s of RTK alone on Campus06, not from HF.
  Report conditional translation and held-out RTK consistency, common
  epochs, no whole-estimator SE(3) fit. Preserve quality reasons,
  submissions, Hold and recovery timing and world/local adjacent steps.
- Diagnostic screening margin for RMSE, P95, and adjacent steps:
  non-regression if candidate <= control + max(0.05 m, 10% of control).
  Compare R5/R0, R5/R3, R4/R3, R5/R4, R3/R2; evaluate recovery within 10 s
  only when return window >=10 s; no GNSS submissions during natural gaps.
  This is a proposed regression screen, not an acceptance specification.
- No retuning from held-out results. Failure of diagnostic criteria is
  evidence, not infrastructure failure. Prioritize independent cross-dataset
  and controlled long-outage/false-fix validation before promotion.

## Limitations

Campus06 is independently held out within the same dataset family, not
a separate sensor platform. GroundTruth.TXT provenance and physical point
are not independently certified. This experiment cannot settle all 178 s
outage or false-fixed GNSS recovery questions.
