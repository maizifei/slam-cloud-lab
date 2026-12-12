# Run11-C3-B2: translation transition noise × phase, matched startup

Parent d403be28bb4570922766a2061b5cf44c5f3aae4a, Run11-C3-B1
workflow 48814368946, artifact 16550976833 SHA256
004544b2db7018bbaee4cf082ee44856c08a5fb6ca86f01524624f04950d44cb.
All ten cases complete and structurally valid. B1 tightened yaw from
0.01 to 0.001 rad per reference transition: XY phase spread 22.08 ->
3.64 cm, composed ENU-LIO yaw spread 0.554 -> 0.048 deg. B2 exact
deterministic transition spread 0.074cm but worst XY 11.04cm. B1 negative
phase YM vs Y0 mean nonfixed E/N/Z change -4.21/-3.01/+9.06cm,
translation contribution -4.10/-2.78/+9.08cm. B1 nominal XY 6.18cm,
Z 9.72cm; worst XY 9.82cm. Do not promote any model yet.

## Matrix
All Construction Hall Seq2 full at 1x and 2s lag. R0 Run10 unchanged.
Nine other cases share B1 pre-lock noise and same causal motion heading,
E2 raw-entry/trusted-exit Hold and GNSS recovery, 10s normal interval,
phase shift r5->r6, LIO, IMU, extrinsics and priors unchanged.
No V1, new yaw/tilt prior, force rekey, truth or replayed lock transform.

| Model | nominal/-2.5/+2.5s | startup walk | post-lock walk (rad,m) |
|---|---|---|---|
| Y | Y0/YM/YP | [.0001,.0001,.001,.03,.03,.05] | same |
| Txy | X0/XM/XP | same | [.0001,.0001,.001,.003,.003,.05] |
| Tz | Z0/ZM/ZP | same | [.0001,.0001,.001,.03,.03,.005] |

New opt-in adapter.post_lock_walk defaults to adapter.walk, preserving
earlier behavior. Effective walk selected at LIO submission, only when
heading is already locked AND LIO sensor timestamp strictly exceeds the
actual GNSS lock timestamp. No wall time, hardcoded lock time, or oracle.
No forced key at lock; only subsequent naturally occurring transition
factors use the changed model, previous factors untouched.
Noise is centered Pose3 tangent per event, not continuous-time or pure
world ENU covariance. Independent X/Y and Z tightening isolates effects;
do not assume reduced noise automatically improves precision.

## Evidence / gates
Reuse C3-A and B1 actual factor/log lifecycle instrumentation; no HF
core mutation. Report phase_c3b2_report.json. Match each actual r-r edge
to actual rekey measurement time, check pre/post-lock sigmas and Gaussian
model, at least one real edge each side; verify input params. Capture
heading initialization timestamp/fit/span/transform, actual yaw and
translation differences (0.05deg/2cm/0.2s diagnostic tolerances), composed
ENU-LIO yaw at 120/573s. Common startup model does not guarantee bitwise
identical trajectory under asynchronous replay: report startup
comparability separately and do not claim clean isolation if false.
Collect all C3-B1 integrity/coverage/quality and phase rules.
R0/Y0/YM/YP repeat B1 within 2cm for 3D/XY/Z and nonfixed mean Z and
same LIO hash. Horizontal mechanism goal: max phase XY <=8.1cm,
max-min <=2cm, nonvertical stability against same-batch Y0 within prior
tolerances. Retain all Run10 gates vs R0, signed Z bias, Z range/worst,
recovery, GNSS association and Hold differences; preserve failed results.
No automatic promotion or cross-sequence launch. If horizontal phase
robustness passes, later test V1 vertical weighting separately then
jointly; if not, investigate time/observability-dependent process noise
and decoupled physical evolution/centering before tuning further.

Local checks: parameter isolation, earlier variants and YAML/shell/Python
syntax, actual C3-B1 replay lifecycle logs with synthetic modified
post-lock factor sigmas to exercise comparator (not measured results),
premature activation and incomplete case negative test. Full ROS build
and real replay required in Actions.
