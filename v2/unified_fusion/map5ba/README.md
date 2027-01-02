# Map-5 BA–BD
Parent 53292173206: 10/10 jobs succeeded, but Campus09 gap180 accepted
85/177 (3.651m) and sparse20 accepted 28/50 (2.918m) compared with full
212/212 (0.310m). Circle02 was robust. Actual isolated compute total
record-model p95 2.105s Campus09, 1.787s Circle02. Existing record age
budget alone 430ms qualifies 59/218 and 105/156; strict actual IMU-tick
state-age AND record-age gate yields local plan 20/212 and 88/152.

* BA: actual frozen HF replay, original qualified historical anchor held fixed,
  actual AZ measured finish queue + real IMU ticks and existing 400ms state /
  430ms record limits. CDR unchanged, only map delivery or withholding changes.
  Bootstrap itself is not certified on-time. Two sequences.
* BB: re-audit actual AY/AV innovation rejection and temporally consistent
  source-map/LIO relative poses, 3 witnesses, 0.35m/0.05rad, no reference;
  nominal and single corrupted witness plus explicit common-mode ambiguity.
  Separate bounded translation-only global-output shadow (0.25m/s limit),
  score after decisions; **not** graph recovery or accepted factors.
* BC: real same-map / same-scan matcher with four-entry LRU, one-step 5s
  prediction from previous/current already-observed poses. Charge speculative
  prefetch cost to same virtual worker (no free preprocessing), compare peak
  RSS, exact geometry and time budget to AZ. No online-runtime certification.
* BD: actual frozen HF control. If original map CDR too old, causally
  transport measurement to latest already-arrived native LIO state, maximum
  propagation 2.5s, use original map pose and relative LIO increment.
  Preserve all IMU/LIO CDR and anchor, new derived map messages explicitly
  identified. LIO correlation and nominal measurement covariance are
  provisional; not statistically independent or production-promoted. Compare
  against BA on same score cohort. This is not true historical delayed-factor
  insertion, which needs a separate smoother/association contract.
* No changes to HF core or frozen adapter binary. Diagnostic prior setup
  remains reference-assisted and map/ENU frame not physically certified.
