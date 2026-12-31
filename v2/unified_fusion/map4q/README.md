# Map-4Q — frozen HF mechanism robustness and D04 recovery handoff

## Map-4P closeout (run 52924371686, all 12 jobs successful)
The independent archived evidence in this directory records the real 1x replay.
All 727 source scan callbacks attempted, exact shared M sensor tape and frozen
signed HF runtime; GNSS physically absent; 8212 actual LIO factors each, strict
association and actual optimization receipts passed. Original vs guarded
r30_45: 273 vs 620 actual map factors (37.55% vs 85.28% coverage), no rejected
published observations; 348 factors through the extra support-only route.
The graph factor set has 268 common, 5 original-only and 352 candidate-only
epochs (closed-loop feedback differs); old-accepted pose preservation is a
per-call matcher invariant, not a claim about identical closed-loop poses.
Maximum edge-inclusive graph outage: ~52 to ~5 s. Compute p95 ~56.8 to 91.9 ms;
source age p95 ~229.8 to 259.7 ms; candidate max age ~280.4 ms, no deadline;
HF max output gap ~0.051 s. This qualifies a **diagnostic candidate**, not a
production parameter or formal accuracy baseline.

D04: no K12 epoch reaches the 80 correspondence guard (531 audited); 183 near
geometric support cases remain below 80, 348 below mask. MS has 269 sufficient
count/rank cases, no 40% support; no MS-only shadow observations. Qualified
reference-isolated nominal oracle: 52% map 92 vs full map 70 acceptances among
369 epochs. Not evidence for admitting weak matches.

## Additional local evidence (reproducible CI launched separately)
- D07 direct reference interpolation, 727 common exact source epochs; one
  existing frozen reference-derived initial anchor, no whole-trajectory fit.
  3D RMS in meters, nominal reference as IMU: LIO 0.618191, H 0.413562,
  original M 0.100764, radius M 0.084157. Nominal reference as lidar: 0.65594,
  0.41135, 0.082282, 0.067538. Extra-route observations (348) RMS 0.067693 /
  0.046464 m. Frame/CRS, physical IMU scale and calibration still unqualified;
  tuning and testing on the same sequence; no official accuracy inference.
- D07 IMU: all 164451 messages, timestamp and all 37 numeric doubles byte exact
  between normalized input and replay bag; CDR frame label changes from
  livox_frame to imu, so whole CDR is not equal across those representations.
  Six stationary proxy windows: median mean norm ~9.817 m/s². Supports only the
  explicitly assumed g-to-SI scale (9.80665), cannot verify raw physical
  calibration, bias, axis alignment or original raw CDR.
- D04 causal bounded search +/-32m xy, +/-4m z, +/-20deg yaw; original
  guard, split and two earlier scans, unique cluster required. Two synthetic
  shocks recover, both pass nominal 0.5m/5deg post-check. Among 19 natural-loss
  probes, 18 no valid hypothesis, 1 unique but lacking qualified reference.
  Of 12 reference-qualified natural probes, zero unique. Thus no admitted
  recovery factor, no reanchor, no promotion. Search is bounded, not global.
- GLoc handoff: 21 no-initial-pose probes (19 loss, two healthy controls), all
  have three causal scans available; exact native XYZ hashes, map-only 52%
  prior, and relative LIO only; no absolute world pose, reference or seed.
  Only CI artifact contains clouds; use evaluator separately. Do not use the
  bounded recovery result as GLoc success.

## CI DAG (12 jobs, 10 independent initially)
- D07 archived mechanism re-audit, nominal score, IMU sanity separately.
- D04 four independent bounded-search shards; score after all four. Independent
  GLoc input packaging, which does not receive the evaluator.
- Two real 1x D07 radius-candidate runs: controlled map-only blackout at
  [20,50)s after bootstrap and existing ack-driven adaptive schedule (3 s
  freshness, 5 s stale probe). Same M bag/anchor/guard/deadline/runtime;
  only schedule mode differs beyond the already permitted output directory
  and feedback policy. Compare each with locked full-rate candidate and H;
  audit strict graph association, zero GNSS, actual reentry, continuity,
  policy skips, total compute, coverage and graph outage. Do not interpret
  intentional skips as matching errors; adaptive not necessarily better.
  Diagnostic gates are reported, not auto-promoted.
- Historical inputs locked by archive digest, run/commit and exact member tree.

No change to R4, original 17-sequence baseline, signed HF source/binary,
GNSS usage or production map factors. H/M accuracy remains nominal and
conditional. D04 and D07 are not an independent cross-dataset generalization
test; D04 recovery remains blocked pending a qualified GLoc solution.
