# Run11-C3-C2: causal shadow registration and joint-height estimator

Parent 0707d3fd4d199abecf39d6eeba377412c6def221, C1 run 49113312628,
artifact 16678457422 SHA256 f99ba94326d55a9831d8e5428b7fbdc41a7801e579f8d74ea830745e8d181e2d.
C1 D0 additional 18 rejected fixes improved Z RMSE only 0.18 cm and
increased max position correction 3.40 ->16.36 cm. Do not reintroduce.
Long window geometry improves but 60 s fitted pitch changes 0.55 deg
between 100 and 110 s; C1 held-out predictions worse than causal HF.
Raw R0 pair log invalid because LIO history was not retained.

## Replay
R0 and V0 (B3 Txyz-V1), nominal phase, Construction Hall Seq2 full,
1x, 2s lag. No estimator weight or prior changes. Enable existing C1
logging and collect LIO history in raw diagnostic-only mode (no reserved
fixes or new factors); audit >=98% pair validity. Reuse lifecycle,
actual reference factor noise, complete control-point and same LIO
hash checks, C1 repeatability 2 cm. No D0 probe.
Report phase_c3c2_replay_report.json.

## Shadow replay (offline, causal logged callbacks)
Use actual logged GNSS/LIO antenna pairs and timestamps, not ground-truth
control points. Shadow estimator is a Python chronological replay, not
an online fused ROS node. R0 raw is diagnostic only; V0 uses accepted
normal trusted valid non-probe pairs. For each 5s grid decision time T:
- Train only on measurement timestamps in preceding 15/30/60 s ending
  at T-5s, with callback process_t <= T-5s. Reference report strictly
  before T-5s. Require >=60 pairs and age <=0.5s.
- Compare full6 C1 robust rigid fit, exact height model with HF yaw and
  horizontal translation retained, and height model with equal temporal
  block weights. Joint variables roll, pitch, Z translation evaluated
  at LIO centroid. Huber 1.345 scalar height residual, raw sigma.
  Full6 C1 uses existing whitened 3D Huber. No fitted result enters HF.
- Geometry gate minor horizontal RMS >=1m, full rank; separately
  remove oldest/newest 5s, compare roll/pitch <=0.15deg and prediction
  at same pivot <=5cm. These predeclared heuristic screening thresholds
  are not calibrated uncertainty or safety requirements.
- Validation is (T-5,T] with process_t <=T. At least 20 samples and
  recent observation age <=0.5s. Require Z residual RMS <=0.95*frozen
  train-time HF and <=1.05*causal HF (reference report before each
  observed timestamp). Select solely by validation RMS among passing
  candidates (ties shorter window then method).
- Independent future test (T,T+5] with process_t <=T+5; no future
  data in selection. Test disjoint across decisions; each test block
  must have >=20 pairs. Report missing future GNSS, not success.
  Require >=3 independent test blocks and pooled selected RMS <=0.95
  matched causal HF for factor-design *review*, plus replay structural
  validity and repeatability. No automatic factor injection or
  promotion. Formal Hessian covariances are proxies only. Test residuals
  compare sensor consistency, not absolute truth accuracy.
- Report all attempted configurations, gate failures, validation/test
  scores and unselected candidates separately, no post-hoc tuning.
  R0 results diagnostic only, never a promotion candidate.

## Local checks
Synthetic joint fit, rank deficiency, causal availability and mutation
of future test data must not affect current selection. Historical C1
V0 replay with predeclared gates: 17 candidate decisions, only 1 accepted,
one independent test block (49 pairs); selected Z RMS 3.145 cm vs HF
1.295 cm; predictive gate false. R0 historical data unavailable, fixed in
new replay. These are historical diagnostics, not new C2 Actions results.
The new run tests reproducibility and R0 actual pair logging.
