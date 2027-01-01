# DS8 closeout and DS9 final reviewed dispatch adapters

DS8 completed 9/9 Actions jobs from 50417b7095b86050925d4a81353f3f2d3efbb453. Eight compact ZIP hashes and 43 selected members archived under preparation/DS8. The original DS6 failure and B2 historical recovery blocker remain in historical records.

- 52901990631: requested MSN campus06 full replay, runtime_extension. Conditional reference 582 samples 3D RMSE 0.876065 m, 326 fixed-associated samples 0.478525 m. Same scope as DS7, not independent truth. Request and underlying receipt hashes bound.
- 52901990661: requested D07 and Koide indoor geometry, actual compact receipt equals DS6; no unrequested map cases, no localization/registration or formal accuracy.
- 52901990665: verification and frozen fence passed.
- 52901990798: Building00 full 1x distinct DS4 cold compatibility. Five historic core payloads exact; DS4 conversion equality except elapsed_s. All 15 original runtime gates, exact monitor counts (248858 IMU/1244 primary GNSS), 12432 LIO and 880 GNSS buffered factors, no association rejects, max abs dt 14.612 ms. Historical full B2 conversion bytes unavailable. The B2 monitor/full-run checks are not B1 exact callback traces.

## i2Nav diagnostic paired comparison

Common times 11739 samples, 1173.804 s; initial 20 s yaw-only alignment for both trajectories. ADIS-derived local ENU reference transformed to MID360 IMU frame; not absolute geodetic accuracy.

| Metric | Pure LIO | HF fusion |
|---|---:|---:|
| 3D RMSE (m) | 8.111427 | 2.214054 |
| Horizontal RMSE (m) | 7.652342 | 0.988548 |
| Vertical RMSE (m) | 2.690150 | 1.981112 |
| End error (m) | 18.801890 | 0.268745 |

No cross-dataset magnitude ranking or accuracy promotion. Same frozen evaluator; this is diagnostic and distinct from historical B2 recovery.

## DS9 independent validation

- Native request-selected route: RTK Construction Seq2 / runtime_native; retain original B1 exact historical stamp gate.
- i2Nav request-selected route: Building00 / i2nav_compat; retain DS8 15 gates and reference isolation, no history parity claim.
- Geometry: no selected rows; plan must skip actual geometry jobs.
- Evidence/frozen fence, unified discovery/preparation/qualification status and onboarding checks run separately.

The new DS9 request and dispatch_v2 expose six reviewed fusion routes (five native RTK/MSN, one i2Nav compatibility) and four geometry consumer routes. No arbitrary registered sequence, shell or algorithm selection. FPV2/MAG4D remain candidates. The offline plan does not launch jobs; CI consumes the committed request and rechecks case identity. main and frozen algorithms/17-sequence report remain unchanged. Review actual DS9 results before calling the dispatch migration complete.
