# Map-4-A2-R1 / A3-R1 and independent HF H0 diagnostic
Previous run 52663212015: both full native LIO-only replays completed, two
post-replay audit failures, downstream six matching arms/two scores skipped.
Both failed-job ZIPs downloaded and SHA verified; preserve originals, do not
rerun raw downloads/long native deskew replays. No actual previous map scores.

## Root causes and actual local recovery
Source code pinned at c13c5de2b7c714f1a7242fb9867d41a9ead53c74; blob receipts
in LOCAL_PREFLIGHT.json. ROSWrapper sync_measure drains only IMU <= filtered
scan end, ESKF Predict sets current_time_ to consumed IMU, GetNavState and
Output stamp both cloud and odometry with current state time. Reconciling the
quantized latest actual IMU at/before reconstructed filtered end and exact
filtered point count, then requiring unique source, exact cloud/odom stamp
and source-send-before-callback, recovers D03 1993/2021, D04 5183/5189.
Max end minus emitted state stamp 5.913 / 6.350 ms. Not a widened nearest
timestamp threshold, no restamp; 28 / 6 ambiguous callbacks remain rejected.
D03 104/105 retained bins qualified. D04 680/683 (one ambiguous, two
no-raw-scan bins). All original source streams and IMU CDR bytes verified.
D04 2935 low-rate quats exceeded previous 1e-4 gate, max 3.28243e-4;
D03 max 3.39682e-5. Retain raw quaternion, normalize only the diagnostic
pose (existing recorded input bound 2e-3). High-rate quats <1e-4.
Original output uses native rotation matrix, not necessarily exactly the
rotation reconstructed from raw quaternion; the new rigid re-expression
of native world XYZ is called pose-centered native-world geometry, NOT
certified deskewed IMU-frame clouds. No actual HF factor admission.

A3-R1 compares exact same recovered roster and one declared reference-derived
known seed, frozen K12-MS-guard, six independent arms (D03 full/B26/N26,
D04 full/B52/N52); add seed near/planar/rank diagnostic and edge-inclusive
outage. Independent pair comparison retains zero-accept cases in denominators.
Local D03 actual full-map diagnostic: 0/100 accepted, rank 78/support 22.
Seed median near fraction 86.98%, K12 planar 6.52%, multiscale planar 13.76%,
suggesting geometry-support deficit (not a proof of calibration or map frame
correctness). Do not lower gates to manufacture success. CI paired controls
are needed before changing matcher. No query truth trajectory or map fusion.

## Parallel H0 actual native controls
Both D03/D04 independent of recovery/matching; same frozen HF executable
and core (Jazzy runtime identity verified before/after). Build new ROS2
IMU/LIO-only tape from locked native archive: byte-verified raw IMU, unchanged
header epochs, original IMU bag arrivals, native recorded LIO receive mapped
to original replay schedule. No synthetic IMU tail, reject duplicate native
state epochs and terminal LIO with <100ms remaining real IMU support. Local
plans D03 21111 IMU /1991 LIO; D04 136422 IMU /5182 LIO. Preserve D04 two
natural IMU gaps >100ms (max 889.896ms) and test actual graph behavior.
Explicit provisional raw g->SI scale 9.806 from frozen core gravityMagnitude;
no empirical scale tuned against output, cov transformed by square where
provided, no gyro/orientation change. Source axes follow native raw-vector
processing; frame label renamed to imu, base/antenna lever zero (IMU origin;
GNSS off), LIO quaternion normalized under recorded input bound, source epoch
unchanged. Nominal physical scale, extrinsics and D03 moving startup are NOT
qualified; H0 is mechanism/stress diagnostic, not formal accuracy. Original
core static startup unchanged. Actual HF counts, CDR callback receipts,
native association, native binary identity and natural gap diagnostics.
Both map and GNSS physically absent; no fake factors. H0 and A3 provide
independent inputs for next map-only HF integration. True IMU-body cloud
and native rotation matrix/scan-end instrumentation, physical frame/scale,
fixed map binding and factor covariance are still needed for actual M-arm.
No R4, frozen 17 sequence, main, partner branch or GLoc changes.
