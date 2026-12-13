# Run11-C3-C1: height error and reference tilt mechanism

Parent 100a86a75ffd1f5eff071ad60e493eb47e05e86a, B3 run 49088494623.
B3 Txyz-V1 worst XY 6.80 cm, Z 11.48 cm; XY/Z phase spreads
0.67/0.016 cm. Nonfixed mean Z about +10 cm, centered std 7.8 cm.
R0 Z 5.52 cm but 27 extra GNSS factors. B3 V0 relative to R0 height
difference comprises +5.24 cm rotation and +5.32 cm translation.
Hold prevents rekey, not continued optimization of the same reference key.
Do not freeze all DOFs or change default process noise.

## Matrix
Construction Hall Seq2 full, 1x, fixed lag 2 s, nominal phase only.
All cases enable diagnostic logging. R0 repeats Run10, C0 Txyz,
V0 Txyz-V1, D0 V0 plus diagnostic rejected-entry probe. D0 permits
otherwise rejected recovery_window fixes before the first actual Hold
at their raw sigma; not accepted by quality state machine and not
marked trusted. Never permit rejected fixes after first Hold. No GT or
hardcoded outage timestamps in estimator. This is an intentionally
non-production counterfactual: subsequent feedback may change quality,
state associations and Hold schedule, which must be reported, not forced.
C0/V0/D0 retain matched startup and post-lock process model.

## Diagnostics
- Actual causal LIO antenna, GNSS in hf_world, HF prediction, raw and
  submitted diagonal sigmas, process time, gate status, probe and submission.
- Full 6x6 reference covariance in original centered key tangent, paired
  with decentered reference pose timestamps; do not interpret centered
  covariance as ENU covariance.
- Reuse actual lifecycle and reference between-factor audit. Pair logging
  must match quality, buffered factor submission and weighting.
- Retrospective trailing 15/30/60 s robust 3D registration at several
  pre-outage checkpoints and last trusted/entry times. Only normal
  trusted (raw R0) and valid pairs with process timestamp <= cutoff;
  use only earlier reported reference as initialization. Center LIO
  points, weight by raw reported sigmas, 3D Huber, calculate rank and
  rotation Schur information after translation elimination; also
  rx/ry/tz information after eliminating yaw/tx/ty. Report fit/initial
  vertical residual, fitted reference, eigenvalues, formal covariance
  proxy (ignores temporal correlation and LIO uncertainty, not a
  calibrated covariance or independent factor). Never feed fits into HF.
- Record centered covariance and correlation across pre-outage and Hold.
- Report previous B3 repeatability, actual GNSS set and schedule changes,
  initialization differences, 3D/XY/Z and signed Z bias. No automatic
  promotion; no phase sweep or cross-sequence claim. D0 not eligible
  for production even if precision improves.
- Local checks: variant isolation, Python/shell/YAML syntax and numerical
  fit rank/causality test. Actual callbacks/covariance/ROS compile and
  all data audits require Actions.
