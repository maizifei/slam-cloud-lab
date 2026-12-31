# Map-4O — physical-neighborhood normals, nonadmitting candidate screen

## Map-4N closeout

Run 52910698631 completed 13/13 jobs. Exact historical artifacts and
trees are locked. Re-audited shared M CDR from SQLite, both M actual receipts,
and the six source density results; the archived H/M strict pair reports
were verified. D07 5 cm and raw representations degraded K12-MS guard
coverage compared to the existing 10 cm map: oracle (reference as IMU /
LiDAR) 33/31 of 84 -> 13/13 and 13/12; causal warmup 192/727 -> 47/47,
full 273/727 -> 108/106. Neither denser representation qualifies.
Retain the original map and diagnostic ack-then-hf feedback. On a single
byte-identical M input bag ack-then-hf / hf-always yielded actual 275/279
map factors, 8212 matching LIO factors each and zero GNSS. Max graph
outage 52/53 s; compute p95 75.3/97.9 ms. Neither clears the coverage
screen. Old vs current cloud CDR differ; source roster and decoded points
are exact and IMU/LIO/anchor CDR are unchanged. No policy promotion.

## Hypothesis and fixed scope

At 50k map-only deterministic sample vertices, D07 K12 median support
neighborhood radius is 0.1947 m (10 cm), 0.1494 m (5 cm), 0.1483 m
(raw), with normal eligibility fractions 22.66%, 16.37%, 16.42%.
Density and physical neighborhood scale were confounded.

On the unchanged selected map and same nearest-neighbor vertices, retain
every original valid normal and plane. Only fill invalid normals with
nested fixed-meter radius PCA (0.30/0.45 m and 0.45/0.60 m variants).
Minimum 12 points, reject neighborhoods overflowing the 128-point
cap, keep the original eigenvalue/ratio thresholds, and require both
radii to agree within 15 degrees and 5 cm plane-origin difference.
Use outer fit only if both pass. This is a diagnostic parameter choice,
not calibration or general optimum.

Keep the frozen K12-MS-guard primary and all original successful poses.
Retry only when both original geometry stages finally reject for support;
never retry rank, residual, convergence, seed disagreement or split
rejection. Keep the original solver and quality thresholds, plus mandatory
split and held-out cross support on every newly accepted measurement.
This screen does not submit any candidate to HF or publish a pose.

## Parallel workflow and independent gates

12 jobs: independent old-result closeout, map-only neighborhood check and
three map-only builds (D07, D03, D04); after their respective build, run
D07 reference-isolated both-frame oracle and exact actual seed histories
(warmup, ack-then-hf, hf-always), plus D03/D04 actual history regressions;
then final candidate screen. Fail if an original geometry reason cannot
be reproduced, a previously accepted pose changes, or immutable source
hash/epoch checks fail. Candidate admission is never enabled. All rows
contain dispositions/statistics, not candidate poses. Oracle reference
is isolated; causal jobs have no query-reference trajectory.
Candidate screen requires improvement in both reference-frame hypotheses,
at least 10% relative added geometric acceptances in all three D07 causal
histories, no lost old accepts, and no geometric-outage regression.
D03/D04 are regression probes, not independent/held-out accuracy.
Deadline-missed old rows must be counted separately; they are not
an actual live improvement. Extra runtime is offline incremental cost
only; strict producer deadline, closed-loop seed effects and actual
factor admission must be tested in subsequent real 1x H/M replay.
The 75% graph coverage requirement remains unchanged; geometry coverage
does not imply graph coverage, safety or improved positioning accuracy.

## Local preflight

local-evidence/ contains actual aggregate reports from the locked
inputs, not fabricated CI results. Reproduced all 168 oracle decisions,
727 D07 ack decisions and 75 D03 decisions. R30/45: oracle 67 and 64 of
84; causal 613/727 vs 275/727, zero lost and 8 s geometric maximum gap
(vs 52 s). R45/60: oracle 44/42; causal 385/727 and ~44 s gap. D03 is
unchanged (21/75, no added). These are not closed-loop or accuracy
results. No changes to frozen backend, runtime, R4 or the 17-sequence
baseline. Existing one-time known anchor remains diagnostic; no per-epoch
truth is passed into causal/live matcher. H0 IMU unit assumptions remain
non-formal until dataset physical calibration is verified.

D04 local full-history preflight also reproduced all 676 original decisions:
103 accepted unchanged, zero added/lost under both variants; 531 rank and
42 support rejects remain. No deadline-missed row was rescued. This is a
negative cross-sequence gain for the radius treatment, not a general
solution to rank degeneracy. The long D04 coverage gap remains ~576 s.
