# Run11-C3-B1 — reference transition process model × alignment phase

## Prior evidence and objective

Parent: Run11-C3-A commit 8508ef85aba5c04a2842f049dad3c717f2d52906,
workflow 48763437365, artifact 16519732866, SHA256
1d4cae03f80fff9298975b87e89adf815e99615d4ed6e4645b3b2c40d258191c.

C3-A all eight structural/lifecycle gates pass. For 1/2/4s lag the
positive phase XY penalties are 22.38/22.16/22.00 cm. Nominal rekey
occurs after/same update/before last accepted GNSS x marginalization,
with nearly unchanged XY. Marginalization does not erase measurement
information. In all three lags the phase-shifted yaw at 120s is about
-0.65 deg versus nominal approximately zero; the relative yaw explains
the north position difference. Centered r tangent sigma_z(rotation)
jumps from ~0.15 to ~0.57 deg at the last pre-Hold rekey. This motivates
testing stochastic state expansion, rather than lag tuning. It does
not establish the unique physical cause or an independent yaw truth.

## Controlled design

Construction Hall Seq.2 full replay at 1x for all ten cases; lag 2s,
QR, source revisions, front-end, IMU, extrinsics, causal motion-heading
initialization, E2 hold/recovery gate, LIO pose noise, initial alignment
prior, 10s base reference interval, optimizer settings unchanged.
R0 same-batch Run10 B4 control. V1 vertical weight disabled; no force,
tilt prior, new yaw prior or held-out/future/GT measurement.
One-time phase shift at r5->r6 as before, not an oracle schedule.

| Group | IDs (nominal / -2.5s / +2.5s) | adapter.walk (rad, m) |
|---|---|---|
| B0 | E2 / PM / PP | [.0001,.0001,.01,.03,.03,.05] |
| B1 | Y0 / YM / YP | [.0001,.0001,.001,.03,.03,.05] |
| B2 | D0 / DM / DP | [0.,0.,0.,0.,0.,0.] |

B1 changes only stochastic tangent yaw standard deviation per *event*,
not per second (no claim of continuous-time noise scaling). B2 invokes
HF's existing deterministic displacement branch: its measurement
constructor sets modelAsRandomWalkFlag=false for the all-zero vector,
then GmsfUnaryExpressionAbsolut creates a constrained Pose3 BetweenFactor
via Constrained::MixedSigmas, not a singular Gaussian. QR already enabled.
The centered state S_i=T_WL Trans(c_i) should satisfy
S_j=S_i Trans(c_j-c_i) if the physical alignment is fixed. The graph
still creates real r keys and changes the center, transfers information
through constraints and marginalization; no new physical random-walk DOF
in the ideal model. This is an exact-noise-model diagnostic, not a claim
that the finite nonlinear optimizer enforces equality to machine precision
or that a constant physical alignment is an appropriate final model.
No tiny-noise substitution or silent fallback if exact constraint fails.
If hard equality is unstable, preserve failed artifacts and distinguish
numerical feasibility from the mechanism; a separately labeled finite
near-equality experiment may follow. B1 remains a useful isolated test.

## Actual graph audit

C3-A diagnostic patch stays installed. New patch
scripts/patch_c3b_between.py applies after it and is included in both ROS
cache fingerprints to require an actual core rebuild.
On each successful parameterized update, inspect input Pose3 BetweenFactors
whose keys are both r. Log HF_C3B_BETWEEN: update id, old/new key, actual
noiseModel.isConstrained(), actual six sigmas, measured center displacement,
whether both keys are retained in the actual post-update timestamp map,
and first post-update unwhitened SE(3) residual (Logmap of measured^-1
old^-1 new; pinned GTSAM build uses Expmap). The logger queries estimates
only for newly submitted r-r edges, no new factors or optimizer updates;
diagnostic exceptions logged separately and fail integrity, not solver retry.
Compare all actual factors with HF_ALIGN_KEY and actual insertion update
from c3_keys.csv, no reliance on parameter intent alone. All zero-sigma
rows must be actual constrained factors. Store decoded
c3b_reference_between.csv. Residual evidence at first joint update only,
not an assertion about subsequent iterations, nor full joint covariance.
For B2 require max rotational/translation residual norms <=1e-4 rad/m as
a separate diagnostic behavior gate. Before/after published yaw and
centered tangent sigma are reported per rekey, not same-time joint marginals.

## Evaluation and decisions

Use C3-A's data/factor/phase/clock/lifecycle integrity checks; all 10 cases
complete, exact LIO SHA, 16 control-point IDs/raw RTK gaps, >=98% scans,
>=99% global duration, lag runtime=2, no optimizer exception/untracked
updates, actual r/x key lifecycle and r-r factor audit. R0/E2/PM/PP repeat
C3-A within 2cm in all 3D/XY/Z RMSE and nonfixed mean Z, same LIO hash.
Same-phase model comparison may change innovation feedback and accepted
GNSS factors; capture differences in timestamps, association, reason,
sigma, Hold edges and actual key schedules. Do not mistake downstream
feedback for an independently manipulated parameter.

For each three-phase group compute min/max/range XY RMSE, signed deltas
vs nominal, yaw at 120s/573s, vertical offset, recovery/continuity, 3D
and Z gates. Require spread max-min <=2cm and worst XY <=8.1cm, plus
Fixed precision, GNSS coverage, correction/recovery and local continuity
noninferiority vs same-batch E2 (same Run10 tolerances). Record all Run10
gates vs R0, including Z and nonfixed Z; no optimization/promotion based
on a favorable individual phase. A B2 behavior failure must not be
reported as deterministic success. Structural failure fails CI and
preserves partial results; performance failure is explicitly separate.
phase_c3b_report.json contains groups, individual case metrics/gates,
lifecycle, actual noise/residual, replication and pairwise comparisons.

B2 all-phase stable but inferior can support stochastic phase dependence
without yielding a deployable solution. B1 stable and competitive warrants
comparison on more sequences, not immediate production use. If tight yaw
and deterministic re-centering are insufficient, study reference information
transfer/relinearization, causal robust long-window heading, observability
and correlation/deduplication. Do not introduce a new long-window prior
until C3-B1 result is available; do not use the same GNSS twice as
independent evidence. V1 is retained unchanged and should only be combined
after heading stability verified. No production/default changes or
cross-sequence auto-launch/promotion.

Local verification: parameter isolation including prior variants, workflow
YAML and shell/Python syntax, apply new patch on exact C3-A patched HF,
verify pinned GTSAM BetweenFactor/NoiseModel/smoother API. Compile actual
diagnostic method against API-shaped stubs, verify CSV shape. New report
tested on real C3-A lifecycle logs with SYNTHETIC new factor telemetry;
wrong constraint type, nonzero equality error, failed case tests.
Real HF compile and actual hard-equality behavior require CI replay.
