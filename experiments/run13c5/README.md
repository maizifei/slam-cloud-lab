# Run13-C5: quality-aware reference Hold / GNSS recovery ablation

C4 completed the Hold × Tilt Walk factorial. R3 is the default-walk Hold
candidate (not a final production baseline). In Campus03 it sacrifices a small
amount of ATE vs R2 but lowers peak global step; in Campus07 it preserves the
178 s outage endpoint performance of R0 and improves vertical RMSE.
A 3.11 m global recovery step remains in Campus07, with 4.33 m online
antenna-to-returning RTK discrepancy despite approximately 0.21 m difference
between GNSS and LIO endpoint displacement norms. This is an inconsistency,
not proof of a false fix: the reference is conditional and may be correlated.

## Controlled factors
- R3 existing control: default walk, Hold, raw Fixed-only forwarding.
- R4: R3 + previously implemented GNSS recovery quality gate, legacy
  trusted-entry and trusted-exit clock.
- R5: same as R4, raw-eligible entry and trusted-exit Hold clock.
- Enable existing causal diagnostics for R4/R5; no new factors, no threshold
  tuning, no tilt/walk changes, no source rebuild beyond existing caches.
- Reuse C3/R0-R2 and C4/R3 artifacts only after raw bag/UBX checksums,
  exact converted input counts and GNSS match data agree.
- The quality gate uses existing covariance projection, innovation NIS proxy,
  relative LIO endpoint/step consistency, candidate window, soft recovery and
  ramp. GNSS quality is not inferred from GT.

## Evaluation
- Require full LIO/online pose coverage, same origin and parameter differences.
- Match the actual common timestamps and same conditional antenna reference.
- Quantify raw LIO replay differences, actual GNSS factor submissions,
  quality rejection reasons, soft recovery, trusted return, Hold intervals
  and entry-anchored outage error before recovery.
- Report peak adjacent world and local odom steps, first accepted/trusted
  latency and recovery interval availability; lower peak step alone is not
  a win if GNSS recovery is indefinitely delayed or errors worsen.
- Evidence of better behavior in these two sequences is development evidence;
  freeze candidates and perform independent sequence/dataset regression
  before claiming a generalizable improvement. Do not tune on Campus07 GT.
