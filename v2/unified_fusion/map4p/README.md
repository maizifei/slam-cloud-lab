# Map-4P: recover Map-4O and run D07 real closed-loop diagnostic / D04 support decomposition

## Map-4O disposition (run 52917269223)
Six jobs succeeded (D03/D04 map-only models and causal histories, map-only
scale, Map-4N closeout); D07 map model cancelled after the dependency install
step waited for 45 minutes, four dependent D07 jobs and summary skipped.
This was an infrastructure cancellation, not a D07 numerical result. The
failure log excerpt, original Map-4O workflow and successful artifacts remain
immutable. Lock and reuse successful D03/D04 and closeout/scale; do not rerun
the completed jobs. All new numerical jobs use bounded installs and exact
NumPy/SciPy versions matching the successful Ubuntu 24.04 jobs.

## D07: preflight and conditional real H/M mechanism test
Local full-history warmup and HF-always tests use the exact immutable archived
native scans, maps and causal seeds. Together with previous local ack/oracle
reports and successful remote D03/D04 reports, the mixed local screen selects
r30_45; this does not substitute for the independent cloud recovery screen.
No query reference or archived map-pose measurements enter the causal and
live jobs. At the same historical causal seeds (not closed loop):

| history | original | r30_45 | r45_60 |
|---|---:|---:|---:|
| warmup | 192/727 | 506/727 | 256/727 |
| ack | 275/727 | 613/727 | 385/727 |
| hf | 279/727 | 625/727 | 390/727 |

All original accepts are retained at the same seeds. Oracle 33/31 -> 67/64
(84 each). D03 21/75 and D04 103/676 are unchanged. Independent cloud model,
both-frame oracle, three causal histories and complete summary run with the
original Map-4O screen; the candidate replay is conditional on the screen.
Fresh original M replay starts independently. Same byte-exact Map-4N shared M
tape, exact roster/anchor, full-rate and ack-then-hf in both current arms.
Use the identical existing Map-4K ROS matcher producer, unchanged feedback,
400ms source/callback gate and existing innovation/factor gates. Candidate
changes only the in-process matcher callable: original K12-MS result is run
first, and only final support rejects retry the selected map-only extension.
Original accepted poses on the same seed are not replaced, rank/residual/
convergence/split rejects are not bypassed. New closed-loop seed histories
may differ, and their old accepted epoch sets need not be identical.
No edits to original producer files, HF binary/runtime, R4, original 17
sequence baseline, or default selection. Verify signed binaries before and
after, exact callbacks and factor source epochs; audit fallback accepted,
published, actual added factor counts, deadline, trajectory continuity and
max real graph outage. Recompute both pairs vs archived exact sensor H.
Pass the diagnostic coverage gate only if strict H/M gate, >=75% roster
coverage, >=90% published observations admitted, improvement versus current
control and shorter graph outage all hold. No truth accuracy or promotion.

## D04: rank string is not Hessian rank failure here
Local re-audit of 531 rank rejects: all at iteration zero because fewer than
80 K12 accepted plane correspondences (median 8). No actual numerical rank
condition was evaluated by the original matcher for those rows. 183 scans
have fewer than 80 geometric nearest neighbors at 0.5 m; the other 348
meet geometric count but lose effective support through K12 validity mask.
MS improves count/rank for 269 at seed, but zero get 40% planar support at
seed; even the nearest-valid-point counterfactual at the same 0.5m radius
has no >=40% coverage. Shadow MS-only estimate for all 531 gives 263 support
and 268 rank failures, zero split-qualified. Original rank gate unchanged.
At exact coincident native source epochs, historical reference-isolated oracle
and actual causal rank diagnosis show 369 reference-qualified rank rows:
current median near fraction 0.111 vs 0.915 on identical 52% map with
old reference seed, and 92 oracle resolves vs 70 on full map. The old causal
seed-to-nominal-reference median 25.77m is historical, not an error estimate
of the current feedback seed. This suggests seed/overlap failure, not a
reason to relax rank or use a full map blindly; separate relocalization and
causal reinitialization work should be considered. IMU gaps 0.650/0.890s
are separately logged; temporal association does not establish causation.
No reference pose passed to live matcher, no D04 factor admission, no formal
accuracy (reference frame and H0 IMU unit calibration still unqualified).

## CI parallel plan
12 jobs: first wave D07 map-only build, original M live control, D04 rank
and shadow analyses. D07 oracle + three histories depend only on model;
D04 isolated oracle join depends only on rank analysis. Cloud screen consumes
successful old D03/D04/closeout/scale and new D07 evidence. Candidate live
runs only if cloud selection is nonempty; final actual H/M pair after both
live arms. Local aggregate receipts under local-evidence/ are real local runs
except the mixed screen's acknowledged prior sources. CI is not inferred
from local evidence. Coverage and timing are diagnostic; formal precision
and confidence calibration require separate qualification.
