# Map-3-C: actual spatial coverage reduction, with full-map repeat

## Review of run 52537256725

10 of 13 jobs passed. Map-3-A-R1 recovered all three completed native
joint replays and independently scored them on the cloud. All three new
Map-3-B1 live replay audits passed: 5864 actual LIO and 1117 actual GNSS
factors each, with zero map emissions at deliberately masked source epochs.

Same 16 survey controls (13 in fixed-solution source gap), centimeters:

| map availability | actual map factors | in gap | horizontal RMSE | vertical RMSE | XYZ RMSE | gap XYZ RMSE |
|---|---:|---:|---:|---:|---:|---:|
| original guard | 547 | 437 | 4.77 | 12.07 | 12.98 | 13.84 |
| mid-gap 60 seconds | 489 | 379 | 4.86 | 12.33 | 13.25 | 14.15 |
| GNSS return 45 seconds | 503 | 408 | 4.78 | 12.11 | 13.02 | 13.88 |
| gap corridor only | 457 | 437 | 4.77 | 12.08 | 12.99 | 13.83 |

The corridor sparse-score.json was successfully generated before a
separate exact-time comparison assertion failed. Archived output is
11909 native poses vs 11910 baseline, 10286 exactly shared epochs
(86.37%). Both streams have max native interval 58.372 ms; timestamps
shift during initialization/local replay rather than the estimator
suffering an output gap. Recovered local comparison evaluates 11909
of 11910 baseline epochs (99.9916%), 10286 exact and 1623 bounded
linear-position/SLERP-rotation interpolated, at most 56.268 ms input
bracket; 1 outside overlap is omitted, zero extrapolation. Position
difference ENU/map fixed frame RMS 2.31 mm, max 27.50 mm; exact-only
RMS 2.20 mm. This is **trajectory difference** rather than continuous
truth error. No pose/time alignment, nearest-neighbor time pairing or
replay. The repaired scorer independently recomputes sparse controls
and checks the already archived residuals; native cadence and >=99.9%
baseline time coverage remain strict.

Mid-gap 60 s continuous difference RMS 1.60 cm, max 10.11 cm,
first 5 s after map restoration RMS 6.61 cm. Return-gap RMS 0.44 cm,
max 3.50 cm. Raw 20-Hz displacement is not a pure localization jump:
it includes actual robot motion. These sparse controls do not
qualify covariance or broad production accuracy.

Cross normal-radius diagnostic D03/D04 both finished geometry.
Their postprocessing crashed because the loop over metric names
overwrote the map manifest variable. Fixed only that variable; locally
re-evaluated exact original reference and epoch roster, baseline score
reproduction passed. D03 remains 0/54. D04 remains 34/51, 0.10470 m
matched-only XYZ RMSE, 0.81548 deg angular RMSE; all accepted poses
unchanged. No newly accepted frames, 9 wrong-seed probes each, no
shadow admissions. No further radius escalation and no HF promotion.

ROUND_REVIEW.json records actual cloud scores and local recovered
diagnostics, ARTIFACT_LOCK.json locks 11 prior archived members
with SHA and file-tree fingerprints. Cloud independent re-scoring
of the 3 failed reports runs without a repeat of the native replay.

## Actual spatial coverage study

Move beyond synthetic time masks into a true geometric subset of the
frozen independent Construction Seq.1 prior map. Predeclare 20 m XY
tiles at the existing map origin (0,0), retaining tile classes
(ix + 2*iy) mod 4 < n, n=4,3,2,1. Nested classes avoid selectively
keeping areas according to query trajectories, GNSS gap or survey
reference. The exact original map is read offline only to generate
and verify the subset. The runtime matcher uses ONLY the retained
PCD, constructs both original K12 and MS12-6 models from it, preserves
every retained original record in byte-for-byte order and never sees
the omitted geometry. Existing full-map-derived frozen startup
anchor remains identical; this is a tracking/coverage experiment,
not a relocalization benchmark.

| case | retained occupied tiles | retained points / 416818 | actual point fraction |
|---|---:|---:|---:|
| tiles-100 (repeat control) | 53/53 | 416818 | 100% |
| tiles-75 | 40/53 | 321051 | 77.02% |
| tiles-50 | 27/53 | 216842 | 52.02% |
| tiles-25 | 14/53 | 108106 | 25.94% |

Each actual spatial subset was individually generated and checked
locally on locked input map; exact plan, inventories and hashes in
SPATIAL_PLAN.json. The full-map repeat is intentional, to separate
replay timing and numerical repeatability from the sparse-map effect.
The same original LIO/IMU/GNSS/scan/timestamp CDRs, frozen binary,
anchor, covariance, thresholds, publisher deadlines, gauge and all
graph audits are retained. Recompute map normal neighborhoods only
on actual retained point coordinates. Query truth and GNSS are not
used for spatial selection or map registration.

Report map point/file reduction, model support, causal seed tile
reason counts, actual graph factor/lifecycle counts, original
common-published differences, longest actual map-factor outage,
fixed survey scores and bounded trajectory differences. Continuous
truth is unavailable; no formal accuracy or covariance admission.
Not dynamic tile swapping, deployment memory benchmark or
optimized selection of operationally important areas. Real 1x
spatial replay and scoring pending; only map materialization,
synthetic comparator tests and archived recovery validated locally.

11 jobs, 7 independent first-wave (3 score recoveries, 4 live replays)
and 4 independent dependent scorers. All prior R4/17-sequence
baselines and HF algorithm code remain unchanged; only map experimental
runner gets opt-in retained PCD routing. No GNSS/LIO mainline changes.
