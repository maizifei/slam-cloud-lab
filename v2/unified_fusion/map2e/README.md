# Map-2-C2-R1 and C2-D — controlled experimental continuation

## Previous run 52512801299

Three C2-A native HF replays failed before the replay command because
the replay step enabled nounset (`set -euo pipefail`) before sourcing
ROS Jazzy. `AMENT_TRACE_SETUP_FILES` was legitimately unset.
Runtime restore, ABI/self-test, and input restore completed; no HF
precision conclusion follows from these failures. C2-B shards and merge
succeeded; C2-C was skipped. Archived C2-B report and exact artifact
metadata/extracted member lock are included; original stress need not rerun.
All 32 deterministic 5 m seed challenges were rejected per method.
Among accepted small-perturbation tests none exceeded 0.10 m or 2 degrees
of nominal pose (consistency, not absolute truth). Coverage, independent
split pass and matcher time P95 are in C2_B_CI_REPORT.json.

## New experimental guard

Original K12 remains the primary matcher. Keep an accepted K12 pose
unchanged; only its support rejection permits a multiscale recovery.
A successful recovery also requires independent spatial split/cross-heldout
geometry agreement. Do not override original rank, residual, innovation,
or convergence rejection. Local nominal replay of the source-frozen,
causal 562-scan roster reproduced the exact expected decisions: 547
accepted (265 original, 282 recovered), 15 rank rejections. This was
offline, not native ROS or graph injection; timing is not qualified.
The real 400 ms producer deadline, native graph factor counts, continuity,
unchanged gauge, and 16 frozen sparse survey checkpoints decide the
next step. No admission or promotion.

## Independent parallel tasks

- C2-A-R1: re-run K6, K12-K6-guard, MS12-6, and new K12-MS-guard.
  No recompile; same signed binary/ABI, sensor CDR, anchors, fixed map and
  graph algorithm/configuration. Keep GNSS off. Source ROS with `set -eo
  pipefail`, and check imports before starting replay.
- Each arm's C2-C-R1 score is independent of all other arms; no need to
  wait for every replay or stress shard if one fails. Reference stays
  out of the matcher job. No per-query pose alignment or truth tuning.
- C2-R1 guard stress: two 281-source shards, then exact complete merge;
  other methods' completed C2-B results are locked, not recomputed.
- C2-D: two separate prior-map diagnostic cases, D03 (EIL_Box against
  independent EIL_Mix map) and D04 (outdoor_hard_01 official map). Select
  at least 1 s apart by source timestamp over the frozen 60 s clip.
  Use the same previously provided/reference-derived seed once, frozen
  external LIO causal source-and-delivery ZOH (max age 100 ms), raw
  header-rigid scans without deskew, shared seed and map for every
  candidate. No evaluator artifact in geometry runtime. Score separately
  at exact reference epochs, report common-epoch denominators and
  missing reference/estimates; no re-alignment. This is not formal
  prior-map localization accuracy, global relocalization, or HF fusion.
  Reference/frame hypothesis and initial seed dependence remain explicit.
  Frozen runtime manifest and file hashes are verified on runner.

Eight independent initial jobs, subject to runner scheduling; downstream
per-arm/per-case scoring and guard aggregation run as dependencies complete.
Only these experimental scripts, locks, report and workflow are added.
R4, existing 17-sequence baseline and other branches remain unchanged.
