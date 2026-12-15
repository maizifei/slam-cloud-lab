# Run13-D — frozen normal-GNSS regression on MSN-DE Open-sky

## Run13-C6 decision (held-out Campus06)

Run 49480523871, artifact 16855747760 (SHA-256 verified). Six conditions
completed 629.13 s (6291/125822 LiDAR/IMU messages), with 582 common
reference epochs and identical local LIO on those epochs.
R0–R5 3D RMSE (m): 1.018, 2.223, 0.823, 0.869, 0.883, 0.887.
Z RMSE: 0.641, 0.622, 0.159, 0.165, 0.170, 0.170.
Peak world adjacent step: 0.967, 6.577, 1.413, 1.523, 0.184, 0.182.
R4/R5 passed all six predeclared non-regression screens versus R3. R5
missed R0 XY screen by ~0.6 mm (0.870307 m vs 0.869684 m cutoff).
In the newly discovered 199 s natural gap, R3/R4/R5 post-return 10 s
3D RMSE = 1.230/1.505/1.518 m and max adjacent step =
1.523/0.084/0.084 m. The first raw Fixed return is intermittent:
R3 first factor +2 s, R4/R5 first factor +21 s (continuous return resumes
at +17 s); quality gate suppressed submissions for the repeated
recovery_window, not NIS/bridge rejection. R4/R5 Hold exited about +21.10 s.
No inference of false-Fixed detection from this trace. Distinguish delayed
correction from true continuity improvement.

Retain all six conditions for regression. No changes to source logic or
thresholds. R4/R5 remain candidates, R3 and R0 remain controls.
Do not tune on the Campus06 held-out reference.

## Scope

- Open-sky 01_0705_outdoor_open-sky (734.268 s) and
  02_0702_outdoor_open-sky (743.173 s), previously used only for R0 B3
  full-sequence baselines. This is cross-scene regression, not a new
  independent sensor platform.
- Reuse B3 validated split archive download, converter and evaluator,
  and the C5 opt-in quality overlay. Archive parts checked against B1;
  extracted bag, UBX, config and RTK/GT sidecars checked against B3 source
  digests; exact conversion counts, time bounds, lever arms and matching
  hash also checked. Independent runner per sequence, all 6 variants
  sequentially, one full converted bag, free-space floor 12 GiB. No raw
  recordings in evidence upload.
- Score common reference times/antenna point (initial RTK translation
  only, no full-sequence estimator-to-truth fit). Check normal GNSS
  tracking errors separately using >=10 s of preceding contiguous eligible
  fixes; use unchanged C6 5 cm/10% diagnostic margins. Report total
  submissions, quality reasons, Hold time, local/world peak adjacent step,
  and recovery timing both until next gap and across subsequent gaps.
- No new GNSS faults injected in this stage. R0 re-run rather than merging
  historical trajectories, preserves matched epochs and replay conditions.
- Following D: transfer to RTK-SLAM dataset with its native rate, regression
  on all four recordings and controlled dropouts/persistent wrong-fixed
  observations on a clean test interval. Do not declare final baseline
  based solely on same-family MSN-DE or recovery steps.
