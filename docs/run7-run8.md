# Run 7 & 8 experimental contract (Construction Hall Seq 2)

Pinned same data, HF and Super-LIO commits, motion-heading initialization, original GNSS Fixed gate. All default algorithm parameters remain unchanged; experiment variants are opt-in. Each stage is a separate push-triggered workflow. Same cache keys across the two stages except first ROS miss because source changed. Native/data cache recipes unchanged. No private device data.

## Run 7 (backend)
- Repeated 8x baseline; single_alignment and tilt_walk repeat Run6 alternatives; single_alignment_time_gate combines prior candidate with scheduler intervention.
- hold: suppress new reference alignment keyframes while last reliable received GNSS fix is older than 0.5 sensor seconds. Existing key remains optimized. This is not frozen.
- posterior: hold plus one soft Pose3 prior on current alignment key at outage transition (0.005 rad tilt, weak yaw/translation). Causal latest healthy optimized belief. Regularization, not independent observation or calibrated posterior.
- split_hold: hold but reserve up to 2 Hz GNSS fixes after heading lock; they never become HF position factors. Retained to compare matched measurement partition.
- long30/60/120: same split_hold plus one soft tilt prior from robust rigid alignment of reserved GNSS and interpolated LIO antenna poses, only historical data before outage. Fit requires >=12 pairs, >=15m displacement span, >=1.5m minor horizontal standard deviation, minor/major >=0.12, 3D rms <0.2m; otherwise falls back to hold. Fit is in HF world (yaw-aligned with ENU). Loose yaw and translation via covariance; this is a Pose3 approximation, not exact two-dimensional factor. Shared LIO data and temporal correlations remain; sigma heuristic not statistical consistency proof. Actual prior insertion request logged. Compare long-fit against split_hold.
- All front-end trajectories must be bitwise equal for candidate eligibility. No checkpoints used in online estimation. No stronger priors on subsequent scans. Recovery resumes normal rekeying.
- 8x screen both absolute 3D and height RMSE, continuity, outdoor, coverage. Rank by height then 3D, confirm at 1x with fresh baseline and split control if selected. Only human-review eligibility, not automatic promotion.

## Run 8 (frontend)
Same HF baseline (10s rekey, original walk, no anchor).
- baseline: original ESKF update; observational logging.
- fixed: 15D effective estimation in original 18D storage, grav block decoupled from velocity propagation, no gravity update and no cross covariance; unused invertible dummy block, gravity variance reported zero by construction. Not a full refactor to 15D. Retains original static initialization, scaling and bias model.
- soft, soft_strong: initial gravity component std 0.003/0.001 m/s² vs original 0.01; single initial prior, no repeated pseudo-measurement; gravity keeps original normalization and update. This tests regularization, not full S2 error state.
- Each scan exports gravity, both biases, gravity covariance diagonal. Compare HF and independent initial-only yaw+translation LIO proxy against surveyed checkpoints. Proxy uses identical initial 24s RTK interval (no later truth). Screen 8x, confirm selected at 1x.
- Same acceptance gates plus LIO proxy z improvement and SE3-aligned preservation. Gravity constancy is checked mechanically for fixed mode. No claim of true attitude/NEES from sparse position checkpoints.

Artifacts include per-case configs, raw outputs, factor insertion status, anchor event log, LIO filter states, checkpoint metrics, causal motion headings, source patches and summary. Failed variants preserved. Run 7/8 results not available until Actions finishes.
