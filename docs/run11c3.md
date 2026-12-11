# Run11-C3-A — fixed-lag × alignment-keyframe phase, actual graph lifecycle

## Scope and evidence

C2 workflow 48746101826, commit 88f3105c3d81acaf08ffc9b5c36f028947c89be0,
artifact 16506420741, SHA256
5438b1e286bbc303c26a3636b0a737825e8c80b8f76bd1801b6c46c4ec3e3044.
C2 all data/structural gates pass; R0/E2 repeat C1.
Nominal E2 3D/XY/Z RMSE 11.56/6.15/9.79 cm, PM 32.01/27.01/17.17,
PP 30.62/28.21/11.90. PM/PP mean relative yaw -0.516/-0.572 deg,
dominating north error (-31.69/-35.11cm yaw contribution).
All gated cases have identical accepted GNSS timestamps; PP/E2
exact same GNSS state association times. Hold enters/exits at the
same sensor times (112.580/574.551 s). V1 improves vertical error
but still fails the Z gates; retain its code unchanged, do not replay
or combine with lag/phase in this mechanism study.

E2/V1 final pre-Hold key associated state time 112.081 s; the last
trusted GNSS associated state at 109.981 s, difference 2.100 s,
near the 2s fixed lag. PM and PP rekey earlier (109.524/104.424 s).
At 120s E2 yaw +0.019deg, PM -0.534deg, PP -0.652deg.
This suggests, but does NOT prove, fixed-lag marginalization coupling.
HF refreshes variable timestamps from measurement factors; association
times alone are not actual GTSAM marginalization times.
Pinned GTSAM 71a25ca36c084cbad1f872e812d6d97fbadfdb05 exposes
FixedLagSmoother::Result.keysOfDeletedNodes, expiredPendingKeys,
marginalFactorIndices, deletedFactorIndices. Use those actual results
rather than inferring key deletion via cutoff. The timestamp map
may also remove unused/pending keys; distinguish them.

## C3-A matrix — no new estimator or prior

Same full Seq2 at 1x, input, frontend (gravity baseline), extrinsic,
initialization, B4 tilt walk, C2 recovery/hold clock and phase settings.
Only lag duration varies in the factorial study. No V1 multiplier,
new yaw prior, synthetic hold tape, forced rekey, or GT input.
All eight runs use the SAME observational patch; R0/E2/PM/PP repeat C2.

| ID | policy | Phase shift r5→r6 | Real-time lag |
|---|---|---:|---:|
| R0 | B4 | 0 | 2s |
| E2 | hybrid recovery E2 | 0 | 2s |
| PM | E2 | -2.5s | 2s |
| PP | E2 | +2.5s | 2s |
| N1 | E2 | 0 | 1s |
| P1 | E2 | +2.5s | 1s |
| N4 | E2 | 0 | 4s |
| P4 | E2 | +2.5s | 4s |

Only r5→r6 interval changes; subsequent threshold remains 10s.
Compare E2/PP at lag=1,2,4, plus negative-phase reproduction PM2.
The 1s vs 4s perturbation moves the candidate nominal rekey relative
to the expected old GNSS key retirement. Compare actual lifecycle,
not expected cutoff arithmetic. Changes to lag also change optimizer
information/history, so the factorial result alone cannot establish
unique causation. Any GNSS acceptance/association changes are recorded
and must be considered. These are diagnostic settings, not recommended
production parameters. Keep formal main/default at Run10.

## Instrumentation (only logging)

scripts/patch_c3_lifecycle.py applies after instrument_hf.py and
patch_alignment.py, on exact pinned sources and hashed in ROS cache
fingerprints. HF core must rebuild.

1. GraphManager.inl: successful buffered LIO/GNSS expression factor
   logs (HF_C3_FACTOR) measured sensor timestamp, associated navigation
   state time, ACTUAL expression x/r keys and symbol counts. GNSS
   expected one x/no r; LIO expected one x/one r.
2. OptimizerIsam2FixedLag.hpp: upstream already copies the smoother
   before update. Read before and after timestamp maps and the actual
   GTSAM Result after successful parameterized update. HF_C3_UPDATE
   logs actual lag, update ID, pre-update latest timestamp, effective
   max after input timestamp replacements (GTSAM cutoff clock),
   post-update latest, cutoff, retry depth, new factors, x/r counts
   before/after, marginalized/expired counts and actual inserted/
   deleted marginalization factor counts. HF_C3_KEY logs input,
   previous, resulting timestamp and exact marginalized/expired flags
   for changed/input x keys and all active r keys; -1 means absent.
   Entries represent timestamp-map activity, not assumed per-factor
   optimization success; deleted-node flag comes from GTSAM Result.
   No added iterations in matrix. Any retry/exception or untracked
   no-arg update is logged and treated as diagnostic integrity failure.
3. GraphManager.cpp: HF_C3_ALIGN logs actual estimated r key ID, state
   timestamp, creation/dictionary timestamp, optimization count, RPY
   (radians), decentered physical translation, original centered-key
   covariance diagonals and yaw/translation cross entries. Do not
   interpret centered covariance as a decentered translation marginal.
   No extra covariance calculation or factor edits.

c3_lifecycle.py extracts c3_updates.csv, c3_keys.csv,
c3_factor_keys.csv, c3_alignment_states.csv, validates roundtrip of the
x/r timestamp-map counts and update chain. Report for the last trusted
GNSS's actual x key (R0 uses last submitted) and last actual pre-Hold r
creation: relation at first map-insertion update of r, x membership
before/after, actual GTSAM marginalization update/time, timestamp
refresh, old r membership, alignment yaw & covariance snapshots.
Distinguish x not yet introduced, co-resident, marginalized in same
update, marginalized before, or unknown absence. Marginalization
does not erase past information: Schur-complement/marginal factors may
retain it. Do not conflate x key disappearance with erasing GNSS
information; no per-factor index/class lineage claim from counts.

## Gates and interpretation

- All eight complete, 16 exact checkpoints/raw gaps, LIO SHA same,
  >=98% coverage and >=99% baseline global duration.
- Same-batch 2s R0/E2/PM/PP reproduce C2 within 2cm for 3D/XY/Z
  and nonfixed mean Z with exact LIO SHA; repeatability not a
  substitute for structural integrity.
- Actual phase transitions/keys, Hold clock rules, no forced keys,
  no V1 weighting, factor log counts and state association comparison.
- Actual GTSAM lag must equal requested at every tracked update; map
  chain counts and timestamps reconcile; last x marginalization must
  be observed (not inferred); r key creations enter map and actual r
  marginalizations observed, alignment logs match known r keys.
- Retain all Run10 noninferiority and continuity metrics against R0.
  Report nominal and positive-phase XY difference for lag 1/2/4,
  yaw at 120/300, real rekey-relative marginalization status/time, and
  difference of phase effects vs lag2. Flag <=max(2cm,5%) difference
  within each lag as descriptive, not a selection rule for production.
- No auto promotion, no city regression, no phase-tuned schedule.
  If lag×phase interaction is reproducible and lifecycle change tracks
  yaw, investigate old/new reference state constraints and Schur
  complement/relinearization. If lag does not explain effect,
  investigate weak yaw observability/history and random-walk state
  expansion. Only then implement a phase-insensitive yaw stabilization
  candidate, with separate causal/held-out GNSS information handling.

Local verification: patches applied to exact pinned HF files;
GTSAM Result API inspected at pinned commit; C++17 log method built
against API-shaped stubs and round-tripped with parser; missing key,
wrong lag and absent marginal result negative tests; full synthetic
8-case comparator test (C2 data + fabricated lifecycle logs only);
parameter isolation and YAML/bash/Python syntax. Actual HF/GTSAM/ROS
compilation and real trajectory results must be established by CI.

