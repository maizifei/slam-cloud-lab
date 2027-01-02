# Map-5 BH / BI / BJ / BK
Parent run 53301293794: all 10 jobs passed. BC-R1 identical geometry; actual
single-worker wall P95 Campus .320s / Circle .213s, source-ready+compute
P95 .593/.469s (peak ~987/798MiB); not a certified live pipeline. BF historical
lag4 actual map factors 212/212,152/152, zero associations rejected, RMSE
.3119/.1880m vs transported .3098/.1872m. BG actual recovery gap180 3.651→.814m,
sparse20 2.918→1.687m, max single step .353/.963m; no production promotion.
* BH: use measured BC-R1 FIFO availability, charge speculative prefetch, keep
  original measurement CDR and original fixed reference-assisted anchor,
  replay the frozen BF historical adapter with 4s lag and 2.5s past window.
  Separately report admitted factors and old timing controls. No actual live
  matcher pipeline or strict device latency claim.
* BI: in exact Campus AY 180s map outage schedule inject +4m map-X bias into
  one or eight consecutive observations when the map returns. Preserve all
  non-map CDR, headers, arrival, covariance, fixed existing anchor. Actual
  graph admission and trajectory error/jumps, with injected observations
  separately identified. No truth used in intervention. A coherent offset
  may slip through; preserve the negative outcome, do not tune thresholds.
* BJ: exact Circle AV holdout 180s gap / sparse20 tapes. Enable same frozen
  recovery policy only. Compare to AV and quantitate any false activation.
* BK: restore same exact BF executable and native libraries, keep new
  diagnostic switches disabled; rerun prior RTK-SLAM Map4Y scale2 joint and
  GNSS anchor-only input. Require exact CDR, admitted factor counts and
  GNSS epochs; report online trajectory delta RMS ≤.02m and max ≤.10m as
  provisional regression gate rather than exact numeric determinism.
All eight independent jobs can launch at once. No changes to the HF core or
adapter in this turn. Reference-assisted MAG4D geometry and replay-based
timing remain research-only; no certification of map/ENU calibration.
