# Map-3-A-R1, Map-3-B and Map-2-C2-D-R2

## Run 52529138243 recovered locally without replay

All C2-C-R2 map-only scores and both D-R1 cross-scene scores succeeded.
All three Map-3-A1 joint jobs completed the real 1x ROS replay, all
callbacks and actual graph input, runtime identity before/after, and
producer audit through CDR verification. The subsequent native audit
failed reading arm/run/adapter_summary.json because the copied adapter
kept the old absolute output_dir under evidence/prepared/live/run.

The archived evidence contains BOTH disjoint locations, including all
26 original native outputs and the actual callback/factor logs.
recover_joint.py restores the original SHA-locked artifacts, verifies
exact original live bag plus exact old G-anchor GNSS CDR fingerprints
from original archived input bags, copies the native files without
changing bytes, verifies all published pose CDR1 bytes (including
covariance), and reuses the original joint audit, raw/buffered factor
audit, map audit, global export and sparse official evaluator. This is
recovery of the completed experiments, not another HF run. All three
complete local recovery/audit/score runs passed. Cloud independent
reproduction pending. Fix joint.py output_dir at actual replay runtime
and assert required files exist immediately after shutdown; no algorithm,
sensor, covariance or optimizer changes.

Real factors in all three: 5864 LIO, 1117 GNSS, 265/548/547 map.
All 1124 fixed input epochs accounted for: 6 recovery waits, 1118
queued, 1117 submitted, 1 genuine terminal pending rejected; no
input/duplicate rejects, no queued leftovers. Gap 461.4 s; 177/438/437
map factors respectively. Guard source age max 150.075 ms; post-GNSS
recovery first 5s maximum 20-Hz raw step 0.07658 m.
On 16 sparse checkpoint controls, XYZ RMSE K12 0.13648, MS12-6 0.12966,
K12-MS-guard 0.12980 m vs LIO 0.13374 m, G-native 0.59280 m,
G-anchor 0.61350 m, H 0.79585 m. Small gain vs LIO despite horizontal
improvement; vertical remains worse; no covariance qualification,
continuous truth, formal accuracy admission, or production promotion.
See LOCAL_REVIEW.json for exact metrics, control denominators, C2 cloud
map-only scores and D-R1 diagnostics.

## Map-3-B1/B2: controlled light-map availability

Three independent live guarded matcher replays; exactly the same
original 562 scan roster, native GNSS and LIO CDR, runtime, covariance,
anchor and graph configuration. At explicit *source-time* mask
intervals mark map unavailable before matching, emit no observation.
Still receive and verify every scan; original full map remains loaded
(no actual tiling or map eviction), and no GNSS packet is changed.
These masks use the known source-only gap to define reproducible
experimental scenarios, not a future-aware runtime GNSS policy.

- mid-gap-60s: 60 s map outage centered within the natural 461.4 s
  GNSS fixed-solution gap (58 scan epochs).
- return-gap-45s: 30 s before GNSS fixed recovery and 15 s after it
  (44 scan epochs; actual map recovery before real sequence end).
- gap-corridor-only: map available only during the fixed gap plus
  10 s on each side (90 epochs masked); synthetic sparse map coverage.
  No query truth used in any mask.

Audit actual GNSS, LIO, map factors; ensure zero map emissions or
decisions in masked source epochs. Check identical original map poses
outside unavailable epochs, independently account for timing changes.
Score each arm separately at same frozen 16 survey checkpoints; also
compare same-time trajectories in fixed map gauge and raw 20Hz step
behavior during and after mask versus archive unmasked guard. The
continuous trajectory difference is not ground-truth error.
Static/local mask plan tests passed, sparse scorer smoke used identical
archived trajectory (not a real mask result); native tests pending.

## D-R2: map-normal coverage diagnostics

D03 past-twist applied 54/54: all methods still 0/54, seed nearest-map
fraction ~0.87 but MS planar fraction ~0.175. D04 past-twist applied
40/51, guard coverage 29 ->34, matched-only RMSE 0.0679 ->0.1047 m
(changed denominator; not evidence of accuracy degradation at common
epochs); guard P95 353.69 ms offline. Motion compensation alone cannot
solve D03 plane sparsity. Run the original D-R1 guarded model and a
map-only shadow candidate on exact same frozen seed, past-twist inputs
and 1 Hz roster. Preserve original map normals; only reconsider invalid
map points via predeclared k=12,6,24 at 1.3m max radius, with same
variance/eigenratio gates. Immutable map, no query-adaptive normals.
Keep original accepted poses; only support/rank geometry failures can
try shadow model, which must independently pass unchanged full-rank,
support, residual, convergence, seed-disagreement and held-out split
checks. Rank recovery is diagnostic, never admitted to HF. Record
extended-neighborhood rejection breakdown, small-seed perturbation
consistency of recovered poses and deterministic 5 m seed probes.
Score after runtime with exact sparse reference epochs, verify baseline
score reproduction. No reference, GNSS or HF in matching; no formal
accuracy or default algorithm promotion.

Eight initial parallel jobs (3 recover/evaluate, 3 new live availability,
2 cross-scene geometry), five independent downstream scores.
Only experiment files added and the Map-3-A joint experimental runner
output routing / opt-in availability mask changed. R4, existing 17
sequences and production algorithms unchanged.
