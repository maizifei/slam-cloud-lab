# Run13-E3-D-C-R: repair measurement sigma contract

D-C compiled and ran six cases, then failed because its deliberately inflated 8deg factor exceeded the 0.1rad raw sigma ceiling in the audited HF measurement. The graph logged invalid for the first admission and first recovery, while 4deg and 2deg succeeded. See run 50247085560 artifact 17204708317.

Retain original 13 cases, all inputs, gate thresholds, confirmations, relative anchor, priors and graph implementation. Separate raw receiver sigma validation (0 < sigma <= 0.1rad, unchanged original acceptance bound) from effective intentional weight inflation (up to 4 x 0.1rad only for ramp mode). GraphManager's hard maximum remains per observation; non-ramp cases use exactly 0.1rad. Do not modify HF patch or cache. Rejected raw noise cannot be rescued by ramp. Audit every actual buffered receipt against the corresponding delivered yaw/sigma/epoch; fail on an unexpected API rejection. Unit test exercises the exact 2deg -> 8deg case, boundary, excessive raw sigma, NaN and zero. Compare five controls to D-B. No production promotion, physical calibration or independent attitude truth.

# Run13-E3-D-C: causal relative heading admission / recovery

## Evidence and scope

D-B proved initial Bottom relative-gauge mismatch can pollute HF gyro bias. Its fixed gate accepted two early candidates, yielding -0.55878 deg/s Z bias through the outage; a receiver-own relative anchor or a tight prior suppressed it. A healthy Top yaw result concealed large roll/pitch excursions. This experiment does NOT calibrate the antenna, initialize absolute world yaw, or validate full LIO+GNSS+HF.

Reuse exact D-A 84–132s input and D-B artifacts (hash checked). Five unchanged controls: off, top_guard, bottom_guard, bottom_relative_tight, top_tight. Eight new cases: Bottom 2-confirm, 2-confirm ramp, 3-confirm, 3-confirm ramp, 2-confirm ramp tight; Top 2-confirm ramp, 3-confirm ramp, 2-confirm ramp tight. Tight is diagnostic only, sigma 0.001 rad/s instead of 0.1.

Online cases ignore frozen guard labels and other receiver observations. The selected receiver's heading is relative to its own pre-existing anchor; for Bottom this is algebraically equivalent to subtracting the verified D-B offset. Propagate a nominal raw gyro SO(3) predictor at the measurement epoch; release only when existing event/arrival and IMU checks pass. Use quality, wrapped innovation <=10 deg, two/three consecutive nonholdout candidates (reset if invalid or gap >2.1s); no backfill or reanchoring on rejected data. Held-out rows are never used in policy. The ramp uses reported/floored sigma times 4,2,1 after each acquisition, then normal sigma. This is a hypothesis on one known fault, not tuned production gating or a statistically independent innovation test. No bias or GNSS update in the raw gyro predictor. Long GNSS outages can invalidate this fixed-origin predictor; later LIO-based replacement must be tested.

Audit independent quaternion integration and decisions, sample timestamps, exact D-B control receipts and holdout results, actual HF factor buffering and association. Record all 3-axis gyro bias and full RPY; report tilt difference versus the no-heading comparator (not actual tilt error), bias norms and adjacent logged heading changes during recovery (not instant correction). No hard performance promotion gate; next phase needs independent 3D reference, physical calibration, motion excitation and LIO/GNSS position constraints. Negative policy unit tests cover repeated fault, reset, gap, angle wrap, ramp.

