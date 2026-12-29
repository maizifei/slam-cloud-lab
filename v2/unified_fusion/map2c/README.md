# Map-2-B1/B2 recovery and C1 geometry investigation

- Run 52500694524, commit b9f1ff420c626d504449cdd5473db8c7091b1ff7:
  all four actual HF replays passed with identical raw IMU/LIO, 5864 LIO
  factors in every arm and zero GNSS. H 0, recorded 547, live 265/265 maps.
  B1 compare failed on exact timestamp intersection (10286/11909 = 86.37%),
  and B2 was skipped. Map arms had all 11909 epochs identical.
- R1 is evaluator-only: lock ZIP metadata and extracted trees, recount actual
  graph factors, evaluate H at actual map-arm times within a strict 60 ms
  bracketing interval and 30 ms nearest-endpoint bound (fixed before rerun).
  Exact epochs are still counted; no extrapolation, no fitted transform,
  no replay. Independent checkpoint scorer is unchanged and uses the exact
  original survey calibration and hash-verified official control files.
- Local evaluation of the actual artifacts passed (not yet CI reproduction).
  The two producers agreed on all 562 decisions and 265 published poses
  exactly. Repeat HF xyz RMS 2.27 mm; live vs historical HF RMS 4.26 cm.
  Source observation position RMS 1.41 cm on 264 common published epochs.
  Sparse surveyed xyz RMSE (16 / 13 in source GNSS gap), m:
  LIO .133742/.144478; H .795854/.722944; recorded .130188/.140375;
  live-1 .133475/.143917; live-2 .133499/.143945.
  These are sparse controls in a single sequence, not continuous trajectory
  accuracy or evidence of general improvement over pure LIO.
- C1-A: reproduce the live matcher decisions, partition both seed and final
  correspondence support into outside the 0.5 m radius, nearby non-planar,
  nearby planar; report rank, residual, innovation, and convergence even
  for support-rejected and rank-rejected attempts. Longest missing interval
  remains a visibility metric, not inferred error.
- C1-B: two independent chronological shards of 281 scans each, robust
  point-to-point ICP using the same exact source data, causal LIO seed,
  voxelization, radius, Huber scale, iteration and innovation limits. The
  original unconditional 40% plane gate stays unchanged. Separately report
  a predeclared, diagnostic-only spatial split consistency check: both
  independent 1 m checkerboard fits must converge; cross-heldout and full
  split geometry must each have >=80 planes, full rank, >=40% near-map points,
  >=40% planar among near points, <=0.15 m plane RMS; split pose difference
  <=0.10 m and <=2 degrees. This is neither a calibrated covariance nor a
  promoted admission rule. No official controls, archived map estimates,
  GNSS input, HF feedback or new graph factors enter C1 geometry.
- C1-C: compare predeclared map PCA neighborhoods k=6, 12, 24 (same
  0.65 m radius, 0.15 eigenratio, original matcher and unchanged gates).
  Count map normal rejection causes, retained and newly admitted shadow
  estimates and independent split/cross-heldout consistency; no factor
  admission. This specifically addresses local C1-A findings: on the 282
  support rejections only 0.29% of downsampled points are outside the
  map distance, while 64.44% are near non-planar map neighbors. The first
  local shadow ICP shard did not recover support using the split gate.
- Five initial runner jobs (recovery, C1-A, two C1-B shards, C1-C) execute
  independently; C1-B aggregation needs only the two shadow chunks. No
  fail-fast sibling cancellation, no ROS recompile or full replay.
- Subsequent C2 must use a frozen candidate, negative controls, and independent
  sequence evidence before new map-only HF integration; do not loosen the
  old threshold simply to reach coverage. Existing HF, online matcher,
  R4 baseline, previous 17-sequence benchmark and other research branches untouched.
