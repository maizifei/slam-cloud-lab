# Map-2-C2: parallel experimental full online map-only HF candidates

## Accepted evidence from Map-2-B1/B2-R1 and C1

Run 52507907678: all 6 jobs passed, including the original B1 evaluator
repair and B2 score. All four original real HF runs use the same raw
119819 IMU / 5867 LIO messages and 5864 LioAbsolute factors; GNSS = 0.
Sparse 16-control xyz RMSE (all / 13 in source GNSS gap), m:
LIO .133742/.144478; H .795854/.722944; recorded .130188/.140375;
online K12-1 .133475/.143917; K12-2 .133499/.143945.
These are a single query sequence's sparse controls, not a continuous ATE.
K12 producer admitted 265/562, all entered graph.

C1-A: 282 support rejects are full rank and pass all other original
guards; mean 0.2876% outside map distance, 64.4393% near non-planar,
35.2731% near planar. 15 rank rejects remain distinct.
C1-B: robust point-to-point 266 original gate passes, 236 split
passes, zero split passes among originally rejected frames.
C1-C (same residual/support/rank/correction/step thresholds):
K6 413/562 accepted, retains all K12 265, 148 newly accepted of
which 105 pass independent split; K24 only 58. K6/K12 common-pose
difference 0.744 cm RMS (consistency, not absolute accuracy).

## C2 frozen candidates, one independent variable

- K6: same point-to-plane solver, k=6 map normals; identical gates.
- K12-K6-guard: keep K12 when accepted; only on support rejection try
  K6, then require the previously defined disjoint 1m spatial split
  independent fits, cross-heldout support/rank/residual, <=0.10m/2deg
  agreement. Never bypass primary rank or other rejects.
- MS12-6: map-only static normal selection, K12 preferred whenever valid,
  otherwise K6 if valid. Both use 0.65m radius and 0.15 PCA ratio;
  exactly one normal per map point and no boosted residual weighting.
  Local source-only preflight: 183451 original valid normals + 56073
  fine-only normals = 239524 distinct valid points; 548/562 accepted,
  14 rank rejects. K12 all 265 preserved; 282 support and one rank
  reject changed to acceptance. This is an experimental geometric result,
  not yet demonstrated realtime performance, HF accuracy or safety.
- NOMINAL_LOCK.json fixes each of the 562 epoch-level expected decisions,
  from existing C1 and the new source-only preflight. It is consumed
  only by post-replay scoring, never by candidate runtime or perturbation
  solvers. No survey truth used to choose parameters.

## Parallel execution

C2-A: 3 independent real 1x ROS2/HF full-sequence map-only replays.
Reuse exact B1 input-live artifact and pinned native HF binaries; same
sensor CDR, map, anchor, covariance, graph, innovation checks, no GNSS,
no bootstrap change, no feedback to the matcher. Old coverage screen
(80% producer, 90% backend/published, 75% graph/all) remains descriptive
and unchanged. Actual decision deviations, deadlines, graph factor
epochs, continuity and fixed-gauge trajectory changes are retained.
C2-B: 2 independent chronological stress shards, then aggregate.
For every source epoch and candidate, try two deterministic small causal
seed perturbations (0.15m body-x and 3deg world yaw); record retention,
pose consistency, novel accepts and split quality of all novel accepts;
every 18th source scan also challenges a 5m seed error. Require gross
no-overlap to produce no estimate. Wrong-seed consistency warnings are
not measured absolute error (not a global relocalizer). No mutation of
sensors or HF, no truth or factors emitted.
C2-C: after C2-A, evaluate unchanged independent 16 sparse surveyed
checkpoints using frozen calibration, source LIO, H and B1 baseline.
No spatial alignment, query fit, or threshold tuning. C2-B and C2-C
dependencies are independent.

Five initial runner jobs, then two independent aggregates. No prior
workflow rerun or HF rebuild, no change to baseline. R4 and all other
research branches untouched. No candidate is promoted from this same
query sequence; independent second-scene qualification, calibrated
covariance and GNSS/LIO/map joint evaluation remain separate next gates.
