# Run11-C3-B3: combined translation transition model and V1 × phase

Parent: e68f77f34aac35476771fe3a054a77de8c87d1a8 (C3-B2 run
48919891152, artifact 16597274982, SHA256
04b02a40b6356807363aecae5886042dd40585c6fb22a552626c10f0e1e0fd95).
All 10 cases structurally valid. Txy reduced XY phase range 3.187 ->
0.596 cm; worst XY 6.074 cm. Tz reduced Z phase range 7.047 ->
0.295 cm; worst Z 10.710 cm. Txy worst Z 18.544 cm. Tz retains mean
nonfixed Z bias near +9 cm, and rotation offsets part of the translation
gain. R0 Z 5.587 cm; no production promotion.

## Experiment
Construction Hall Seq2 full, 1x, fixed-lag 2 s. Run10 R0 unchanged.
All nine other cases retain E2 hybrid Hold raw entry/trusted exit,
GNSS recovery, fixed startup walk [1e-4,1e-4,1e-3,.03,.03,.05],
existing initialization, sensor inputs, LIO, IMU, extrinsics, priors
and 10 s rekey interval. Only r5->r6 phase shifted +/-2.5 s, no forced
rekey or new prior. Transition noise is centered Pose3 tangent
per event (rad,m), not independent ENU covariance or continuous-time PSD.

| Model | nominal/-2.5/+2.5s | post-lock walk (rad,m) | V1 |
|---|---|---|---|
| Txy (B2 reference) | X0/XM/XP | [1e-4,1e-4,1e-3,.003,.003,.05] | off |
| Txyz | C0/CM/CP | [1e-4,1e-4,1e-3,.003,.003,.005] | off |
| Txyz-V1 | V0/VM/VP | [1e-4,1e-4,1e-3,.003,.003,.005] | on |

Use existing post_lock_walk selection only after actual causal motion
heading lock. No GT-based intervention. V1 uses the existing C2 scalar
Huber heuristic: sigma_z *= sqrt(clip(abs(residual_z_lio)/(1.345*sigma_z),1,9)),
only for accepted normal trusted fixes, valid causal latest alignment
and LIO prediction. XY sigmas unchanged directly. No new GNSS observation
or independent innovation assumption. Feedback via changed HF state may
change subsequent quality or scheduling; observe rather than force it.
C2 explicitly prohibited phase+V1; B3 adds default-false
adapter.allow_phase_vertical_combination. Only B3 V-series sets it.
All other guard conditions, defaults and V1 algorithm unchanged.

## Evidence and decisions
- Preserve C3-A/B1/B2 actual rekey/lifecycle audit, including all actual
  r-r factors and pre/post-lock noise model, startup comparison, timing,
  quality, coverage, continuity, signed height, recovery metrics.
- Audit V1 parameter enable/opt-in, normal trusted/model-valid predicates,
  per-fix vertical multiplier, unchanged XY sigma, quality sigma log
  correspondence. A correctly inactive V1 is valid structural evidence
  but not proof of effectiveness; report pre-gap weight exercise separately.
- R0/X0/XM/XP repeat B2 within 2 cm in all 3D/XY/Z and signed nonfixed Z,
  identical LIO hash. Init comparison within 0.05deg/2cm/0.2s among nine.
- Compare matched phase X->C and C->V, actual rekey/Hold timing,
  GNSS membership/reasons and association shifts. If feedback changes
  accepted set/schedule, qualify direct attribution.
- All phases: max XY <=8.1cm, max-min XY <=2cm, max-min Z <=2cm,
  max Z <= same-batch R0 Z +2cm, max nonfixed Z <= R0 nonfixed Z +2cm,
  all inherited Run10 gates, all nonvertical stability vs X0 gates.
- Report phase_c3b3_report.json even if performance rejected. Missing
  structural evidence fails CI. No automatic promotion/cross-sequence launch.
  Any later review candidate must pass accuracy, integrity, repeatability
  and startup gates; V1 must be exercised pre-gap in all phases.
- Local verification: compare legacy renderer versions, isolate all
  B3 parameters, YAML/Python/shell checks, unchanged vertical_weight.h
  standalone self-test, synthetic comparator fixtures derived from B2
  logs (not measured B3 metrics); negative controls for premature walk,
  invalid multiplier and missing case. Full build/replay in Actions.
