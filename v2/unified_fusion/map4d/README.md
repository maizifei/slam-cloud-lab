# Map-4-A4 / A5 / H1 — independent next round
Previous run 52669047625, all 12 jobs passed; 20 consumed ZIP digests and
extracted trees independently verified locally. ROUND_REVIEW.json contains
the actual previous CI receipts and fresh local archive preflight. No
prior-map observation is yet qualified for formal HF fusion.

## Result and disposition
- A2-R1: D03 1993/2021 and D04 5183/5189 unique cloud/state source pairs;
  retained bins 104/105 and 680/683. State time preserved, not restamped.
  Pose-centered native-world geometry is not independently certified IMU
  body cloud. Original failed audit evidence retained.
- A3-R1: D03 full/B26/N26 accepted 0/1/30 of 100, respectively. N26
  reduces normal support deficit but longest edge-inclusive outage 53.95 s.
  D04 all full/B52/N52 accept exactly same 51/677 (7.53%); pairwise accepted
  pose differences ~1.2–1.9 cm RMS but 629.00 s uncovered postseed tail.
  No accuracy inference from pairwise agreement. D04 median fixed seed
  near fraction on full map 9.25%, suggesting overlap/seed failure, not
  simply density, unlike D03. Both need geometry-vs-pose discrimination.
- H0: D03/D04 real input 21111/136422 IMU, 1991/5182 LIO; actual native
  LioAbsolute receipts 1987/5181, GNSS/map zero; pending zero.
  Max association 10.64/12.19 ms < 25 ms. Frozen core identity unchanged.
  2091/13543 HF output samples. D04 gaps 0.650/0.890 s produced output
  intervals 0.650/0.936 s. Local H1 re-audit: first gap crossing max step
  2.198 m; normal-cadence 5 s recovery max step 1.431 m; second gap crossing
  0.066 m and recovery max 0.094 m. Factors and optimized state resume
  after both gaps; finite bias, nonnegative covariance diagonals. This is
  mechanism pass, continuity quality unresolved, not a formal precision pass.
  Raw first-second median norm ~0.999/0.992 (g hypothesis supported but
  physical axes/scale and stationary initialization remain uncertified).

## Independent parallel jobs, no long sensor replay
- A4 (3): D03 full/N26, D04 full. In a separate evaluator, compare fixed seed
  overlap with a nominal per-epoch reference pose, interpolation only within
  <=150 ms true bracket and no extrapolation. Frozen matcher also run from
  that oracle pose; reference/results MUST NOT feed actual matcher, HF, or
  calibration. This distinguishes seed discrepancy from residual map coverage
  and geometry support, conditional on nominal frame hypothesis.
- A5 (3): D03 N26, D04 full/N52. Causal shadow: last earlier accepted
  map pose correction propagated using immutable native LIO. Previous
  result eligible only after source availability + declared fixed 250 ms
  diagnostic delay. No per-frame reference/evaluator dependency. No loosened
  gates, no map update, no HF feedback; report paired losses/new accepts and
  edge-inclusive outages. This is not actual online latency, not admission.
- H1 (2): exact existing H0 archives, independent factor receipts and
  optimization/bias/covariance/step audit with natural gap windows.
  No map, GNSS, reference, new build or new replay. H0 core stays frozen.

Actual local D03 N26 A4: 99/100 nominal-reference association,
62/99 oracle accepted, fixed-vs-nominal reference median position difference
0.542 m; median near support 0.857 -> 0.976. A5: 36/100 accepted vs 30/100,
0 lost, 6 newly accepted; longest outage unchanged. No promotion.
Independent H1 local audit passed for both datasets. CI reevaluates all
eight jobs; no claimed results for D04 A4/A5 until completion.

## Next gates
Only after diagnosing coverage/seed and map observation robustness: instrument
native body cloud + true R_world_imu and exact source epochs (not quaternion
reinterpretation); independently qualify raw IMU SI units, physical frame,
map/lidar rigid binding and covariance. Then run source-locked H/M diagnostics
with GNSS OFF using same exact IMU/LIO tapes and frozen HF executable,
preserve failed/absent observations, then independent scoring across datasets.
No R4, 17 frozen sequences, main, partner branch or GLoc changes.
