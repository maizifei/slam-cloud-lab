# Access-07-C: building00 1 Hz OEM7 + Super-LIO + HF

Baseline evidence: Access-07-A rerun 50482387116; Access-07-B full 1x/2x run 50482415227. 12,436 full LIO poses, 248,858 monitored IMUs, identical logged accuracy at both rates. SE(3) RMSE 3.660 m; initial-30s yaw+translation RMSE 8.117 m. All gates passed. Direct pointwise equality not yet established.

## Parallel jobs
- C1: restore and hash-check D1 normalized ROS2 cache; audit both GNSS receivers, per-stream cadence/status/covariance types, accepted counts and ENU sigma distributions. Require monotonic OEM7 near 1 Hz and >=50 eligible observations in first 120 s.
- C2: restore same verified cache; reuse existing pinned HF/Super-LIO build caches if available, otherwise use the known build commands. Generate a separate one-Hz adapter overlay; no changes in RTK-SLAM defaults or prior workflows. Run existing synthetic self-tests, identical sensor-only static start and original MID360 parameters. Short 120 s 1x replay with OEM7 only. Both jobs upload partial evidence even on failure.

## Initial engineering choices, not calibrated optimum
- HF QR, existing baseline graph, no hold or innovation/recovery ablation. Patched Super-LIO runs baseline gravity mode at same pinned revision; check within-run pure LIO against prior trajectory metrics.
- Causal motion heading via timestamp-matched antenna motion, >=10 GNSS pairs, >=5 m horizontal span, <=0.6 m initialization residual and <=12 deg sub-window yaw difference; no inferred dual-antenna yaw or RTK-fixed quality.
- At 1 Hz, continuity <=1.6 s and <8 m step; require two consecutive candidates. Reject negative status, invalid position, unknown or non-positive covariance, horizontal sigma >5 m or vertical sigma >10 m. Use reported covariance, floors 0.10/0.10/0.30 m. Position measurement rate 1 Hz; retain preexisting covariance violation threshold of 10 and Huber parameter. No F9P factors.
- The HF output reference is named base_center by the shared adapter, but its offset is zero so it coincides with the internal IMU evaluation point. The antenna lever is taken from the D1 contract (vendor nominal chip offset). The GNSS ENU origin is first eligible GNSS observation, not truth origin.
- Pose truth is read after shutdown; common-time comparison uses LIO yaw+translation and HF translation-only fit for the first 20 s of common overlap, then freezes each fit. Also record common-window global yaw alignments and HF initial yaw fit to distinguish residual shape from causal heading. These are relative-to-truth diagnostic errors, not geodetic absolute error.
- Gates validate process survival, sensor delivery, trajectory count/span, causal heading lock, GNSS factor-submission calls and truth overlap. Factor submissions are not proof every factor was optimized. No hard precision-improvement gate until the 1 Hz baseline has been measured.

Next after successful C: full-sequence HF regression, compare raw GNSS/LIO/HF in documented common frame, classify natural degradation and investigate vertical drift and GNSS recovery; verify 2x fusion independently.
