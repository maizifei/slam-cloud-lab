# Map-3-D: causal map localization scheduling; low-coverage failure closeout

## Map-3-C run 52552726441

9 jobs passed, one coverage gate failed, one dependent evaluator skipped.
All three archived score-recovery jobs passed. All four true spatial native
replays completed with identical runtime and source tape, including the
tiles-25 stress arm. Same 16 sparse survey controls, 13 in GNSS fixed gap:

| map retained | map factors | in gap | horizontal RMSE cm | vertical RMSE cm | XYZ RMSE cm | gap XYZ RMSE cm |
|---|---:|---:|---:|---:|---:|---:|
| 100% repeat | 547 | 437 | 4.78 | 12.06 | 12.98 | 13.83 |
| 77.02% | 343 | 255 | 5.46 | 12.74 | 13.86 | 14.84 |
| 52.02% | 79 | 60 | 9.77 | 7.86 | 12.54 | 13.31 |
| 25.94% (failed coverage; diagnostic only) | 2 | 0 | 50.19 | 35.28 | 61.35 | 67.94 |

All 5864 LIO/1117 GNSS factors in each. The 50% subset's slightly lower
aggregate XYZ error does NOT establish superior accuracy: horizontal error
doubled; fixed-map trajectory difference vs unmasked original RMS 10.70 cm,
vs 2.38 cm for 77%, and 0.217 cm repeat control. The corridor time mask's
2.31 mm position difference is of comparable magnitude to the full-map
repeat difference, not an effect size establishing superiority.

Tiles-25 failed the original >=20 map factors audit after all native replay
and publisher CDR checks completed. Preserve the failure and recover
integrity-only diagnostics from same archive. 2 factors, 0 in 461.4 s
source fixed-solution gap, longest map factor-free duration 545.38 s;
20-Hz maximum displacement 1.2961 m in GNSS return first 5 s, over
50.137 ms, same-time LIO displacement 0.06260 m. The raw step includes
motion, but this large discrepancy coincides with resumed GNSS factors.
Do not remove the >=20 admission gate. An explicit low-count diagnostic
path audits actual observations and runs exact sparse scorer without
claiming coverage pass. Local full archive recovery and independent
sparse score already passed with the above numbers; cloud re-verification
without replay pending. See ROUND_REVIEW.json and ARTIFACT_LOCK.json
 absolute continuous truth absent.

Sparse map usefulness is determined by weak-GNSS geometric constraints,
not simply by total point retention. Do not promote tiles-50 or tiles-25.
Future optimized spatial retention must be designed from independent
mapping data and application-side coverage requirements, not query truth.

## Map-3-D1 actual causal map scheduler

Same fixed-only GNSS input, LIO/IMU/scan tape, frozen map anchor,
same map matcher and HF backend binary, noise, GNSS insertion and
robust gates. Add a read-only GNSS subscriber to existing matcher
node only in opt-in experiments. Scheduler uses source epoch <= scan
epoch AND actually received callback before scheduling, never a fixed
future outage, online HF state or query reference.
- Freshness: 0.3s, recover only after >=2s uninterrupted valid fixed tape.
- Motion consistency: horizontal 2s GNSS and LIO antenna displacement
  vectors in frozen ENU (known map transform and lever arm); compare
  <=0.5m+0.1 times larger horizontal displacement. LIO position and
  rotation interpolation uses observed brackets <= scan time and span
  <=0.2s; unavailable history or mismatch keeps matcher active.
- Watchdog: attempt at least every 10s while healthy, i.e. time since
  previous attempted scan; not a guarantee of a successful observation.
  All gates affect scheduling only; no changes to GNSS factor acceptance.
  Covariances and thresholds are provisional experiments, not production
  GNSS integrity criteria. NavSatFix status=0 alone is not a general
  fixed ambiguity indicator; this tape is already fixed-only.
- age-full: full map, fresh/continuous fixed-only condition.
- motion-full: full map, add motion consistency condition.
- watchdog-full: full map, motion + healthy 10s watchdog.
- watchdog-75: same scheduler on previous exact 77.02% spatial subset.

All prior map matcher source scans are received even when scheduled
off. Every GNSS/LIO callback and scheduling decision serialized in
arrival order, audited against exact original CDR, and pure decision
reproduced from only callbacks observed before decision and eligible
source times. Same-geometry published pose and factor association
checks; no scheduled-off epoch produces a map observation. Report
attempt/skip counts, reason counts, summed compute diagnostic (different
runners; not a precise speedup), coverage, native factor counts,
gap-period map factors and same-geometry independent sparse score.
No dynamic map eviction, true runtime future knowledge, GNSS filtering,
covariance qualification or production promotion.

Synthetic unit tests passed future-stamp exclusion, continuous recovery
reset, motion mismatch and lack of LIO brackets, watchdog. Real locked
input offline delivery-order fixture yields 456,457,467,467 attempts
out of 562 with zero skipped inside fixed-solution gap; actual ROS callback
timing may differ. This is preflight only, no new native scheduling
results yet. Per experiment its own same-map always-on control from
Map-3-C (tiles-100/75). Four live replays and one offline archive recovery
initially run independently; each live arm independently triggers a
score. R4/17-sequence baselines and HF native algorithm unmodified.
