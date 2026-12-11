# Run11-C2 — pre-outage vertical robustness and schedule-phase sensitivity

## Decision from C1 and offline C2-A

Run11-C1: workflow 48730640235, artifact 16497453599,
SHA256 0806901db9624896d123665410870d878af62fa4a61c4ec7c42429b14ef063d6,
commit f60d0705b8af4d070d0bcece56273a3178b38a57.
All integrity checks and C1 repeated references passed.
E1 did create r10→r11 exactly at 110.544056 s but degraded 3D/XY/Z
to 25.90/20.77/15.48 cm. Stop forced-boundary creation.
E2 (raw entry/trusted exit) reproduced R2's horizontal advantage and
had 11.51/6.11/9.75 cm RMSE, vs R0 17.03/16.12/5.49 cm.
E2 nonfixed mean Z +8.81 cm, centered std 6.16 cm.
The inter-case Z offset is mainly decentered alignment translation.

C2-A: match source RTK metadata (rtk-slam-eval pinned commit
f2921a58caf5a87c1f4f73b48c6f2a5e35f92924, Seq2 rtk.txt blob
f3462657b3169d0a6525c6ce22c87beb715e1d30) to C1 E2's accepted GNSS
timestamps, interpolated raw LIO antenna pose and latest alignment report
at/before each GNSS sensor timestamp. WGS84 ECEF→ENU using saved origin,
then apply inverse ENU heading alignment. Antenna lever arm
[0.023,-0.023,0.090] m in IMU frame. Absolute model residual z:
GNSS_W.z - (R_WL p_L_antenna + t_WL).z. These are reconstructed
diagnostics, NOT the exact callback innovation; the interpolation may
use the next LIO sample (offline only).

| t (s) | accepted n | mean LIO-referenced residual z (cm) | median decentered t_z (cm) |
|---|---:|---:|---:|
| 80-90 | 100 | +0.21 | +0.91 |
| 90-100 | 100 | -0.90 | -0.42 |
| 100-105 | 50 | +0.89 | +0.62 |
| 105-108 | 30 | +3.77 | +2.76 |
| 108-110 inclusive | 21 | +9.15 | +4.94 |

At 110.0 s (still accepted), GNSS vs HF antenna residual +15.66 cm,
GNSS vs aligned raw LIO antenna residual +27.90 cm, decentered t_z
+6.30 cm. At 112.0 s t_z +7.57 cm, at 113.0 s +6.47 cm.
The normal r10→r11 switch at 112.077 s does NOT directly introduce a
positive ~9cm jump in E2. Bias already increases before the raw outage.
R0 accepts suspect RTK; do not target its particular z state or
re-admit anomalous fixes. Causal absolute truth inside the outage is
not available except sparse survey checkpoints.

**Change from proposed E3:** defer the outage-boundary height continuity
prior: it may preserve an already biased state. First test a soft,
directional GNSS robustness heuristic and record actual signed
callback residuals. No new factor using historical GNSS, no oracle
offset, no truth or dataset timestamp in the online estimator.

## Frozen C2 matrix (Construction Seq2, 1×, same-batch)

| ID | config | perturbation |
|---|---|---|
| R0 | B4 tilt_hold | none; reference |
| E2 | recovery hybrid | none; C1 reproduction |
| PM | E2 | only r5→r6 age threshold 7.5 s |
| PP | E2 | only r5→r6 age threshold 12.5 s |
| V1 | E2 | vertical sigma multiplier only for normal accepted trusted fixes |

PM/PP perturb one normal interval after startup, not the entire
period or Random Walk covariance. All other intervals retain 10 s,
all remain suppressed during Hold, no forced key. Both shift the
phase of subsequent normal keys by approximately ±2.5 s.
Actual first five key events must be identical to E2 and r5→r6
must occur at the expected shifted time and age, with one matching
HF_ALIGN_PHASE record. No changes in nominal noise, recentering,
relative factor, initialization, or recovery policy.

V1 uses the previous already-reported decentered transform, raw
causal LIO antenna point (already needed by the gate), and signed
vertical residual r_z = GNSS_W.z - (T_WL p_L_antenna).z. Apply
sigma_z' = sigma_z * sqrt(clamp(abs(r_z)/(1.345 sigma_z),1,9)).
This is a scalar Huber IRLS-style robustness heuristic, not independent
NIS, not a covariance-consistent fusion of correlated measurements.
The cap limits sigma inflation to 3×. It does not directly modify
GNSS accepted/rejected decision, clock, XY sigmas, recovery candidate,
ramp or soft-recovery. Whole-factor Huber and later estimator feedback
can still affect horizontal poses and future gate decisions; record
those rather than assume equality. Eligible only for accepted,
trusted innovation_pass; causal model state timestamp <= fix
timestamp, state age <=0.5 s, report timestamp <= processing time,
LIO preceding sample age <=0.2 s. No use of future callbacks. Skip
weighting if stale/unavailable. Existing sigma floors and GNSS noise
remain unchanged. Fixed generic Huber k and cap, not fitted to survey
checkpoints; no combined PM/PP+V1 case in C2.

## Evidence / gates

gnss_vertical.csv: signed HF and aligned-LIO vertical residual,
latest alignment state/report/processing times, causal LIO age,
normal_trusted/model-valid flags, sigma before/after, multiplier;
all gated evaluations except lio_unavailable. Report the same pre-gap
windows from C2-A using actual callback residuals. V1 must actually
exercise a non-unit vertical multiplier before first raw gap; log
must agree with main quality log and exact weight equation.
R0/E2/PM/PP must never apply this modifier; no direct change to XY sigma.

Same 16 survey checkpoints and raw gap, same LIO SHA and coverage,
factor logs and timestamp associations, Hold clocks, no force, actual
key schedule, unique IDs and chain consistency. Both R0/E2 must repeat
C1 within 2 cm on 3D/XY/Z and nonfixed mean Z; exact LIO hash.
Use same-batch R0 for every Run10 accuracy, continuity, recovery and
factor coverage gate. XY preservation vs E2 within max(2cm,5%).
Report PM/PP all original gates but phase sensitivity is specifically
their XY preservation versus E2 (the known Z failure is not hidden).
V1 eligible only for cross-sequence validation if all cases structurally
pass, references repeat, all V1 performance gates pass and both
phase ablations preserve XY. This does NOT test V1 under perturbed
phase itself; a combined/independent test is needed before promotion.
If V1 fails or phase sensitivity is severe, analyze evidence before
further implementation. No automatic Stadtgarten replay in this
batch and no production/default change.

Local smoke tests: standalone C++17 vertical/clock self-test,
upstream patch application, parameter isolation, syntax, positive
synthetic comparator fixture and negative missing-phase-log/bad-weight
fixtures. Actual ROS compile and real-time replay are performed by CI.
