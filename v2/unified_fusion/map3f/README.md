# Map-3-F: joint lightweight geometry + causal registration scheduling

## Map-3-E evidence review (run 52612662639; 8/8 jobs passed)
Independent 16 survey points (13 in the source fixed-GNSS gap); no continuous
ground truth. All native arms kept 5864 LIO and 1117 GNSS graph factors.
- Balanced-52: 216842 points, all 53 spatial tiles, 547 map factors (437 in
  gap), 0.129617 m XYZ RMSE, longest map gap 16.314 s.
- Balanced-26: 108106 points, all 53 tiles, 468 factors (430 gap), 0.130467 m
  XYZ RMSE, longest map gap 25.478 s. Only 5175 K12 valid points vs 76806
  for balanced-52, with 46089 covered by K6 only. Equal-point prior
  tiles-25 geometric omission had just two map factors, none in gap;
  original map-count screen failed.
- Historical-light: 272031 points in 16 of 53 20m tiles, 472 factors (437
  gap), 0.129873 m XYZ RMSE, longest map gap 39.520 s.
Do not extrapolate this one sequence pair to all environments or equate 1m
occupied voxel preservation with unchanged map quality. No covariance or
formal accuracy admission, no candidate promotion.

## Concurrent experiments
F1/F2: 10 s watchdog with balanced-52, balanced-26 and historical-light.
Exact same retained map bytes, archived same-geometry E1 controls, same
K12-MS-guard and signed HF binary, exact original LIO/IMU/GNSS tape. Verify
callback order/reproduction, no future stamps, exact comparable registration
outputs, graph counts, sparse scores and same-map fixed-gauge trajectory
difference. No GNSS factor filtering, no query fit or truth used online.
Each score depends only on its own native job.

F3: source-time-only translation impulse diagnostic on archived 25% failure
and 100% stable control, using last two causal LIO source epochs with capped
extrapolation. Trigger if raw translation increment minus LIO prediction
exceeds 0.20 m. Keep raw HF orientation exactly; unwind residual offset
at 0.25 or 0.50 m/s. Raw HF graph and output untouched; prefix test includes
recovery. Local preflight: two triggers in stress, max recovery 5s raw
1.2961 m, fast 0.0972 m, residual 0 at +5s. Slower 0.0870 m, 0.233 m
disagreement at +5s. Zero triggers and exact unchanged output for stable
control. This is source-time replay, not arrival-time online qualification;
raw pose disagreement is not true error. Not suitable for promotion.

F4-P: map-only preflight at 108106 original points, same exact quota in
each occupied 1m voxel. Compare compact patch, hybrid and normal-priority
against balanced-26 with the original normal model thresholds. All four
variants retain all 53 tiles and 28670 occupied 1m cells. Local normal-priority
K12 valid 14497 vs 5175, union valid 64894 vs 51264; source-map point-nearest
valid-within-0.5m fraction 56.28% vs 47.97%. Source-map nearest distance p95
increases 0.352 -> 0.401 m. These are representation diagnostics, not
registration accuracy. Reproduce exact candidate digests and model counts.

F4/F5: because source-only preflight passed locally, concurrently run the
frozen normal-priority-26 map with always-on matching, to isolate retention
choice. No synthetic/averaged point coordinates. The original map supplies
only selection and immutable bootstrap; native registration and normal
models use the retained PCD only. Same original graph gate; same-budget
control is the locked E2 balanced-26 score. Separate promotion decisions
after complete native evidence. No changes to optimizer, frozen R4 or
17-sequence baseline.

Seven independent jobs can begin immediately; four independent scoring jobs
are dependent only on their own replay. CPU clock comparisons across runners
are diagnostic and not speedup guarantees. Before generalization, test
additional independent map/query sequence pairs and natural GNSS failures.
