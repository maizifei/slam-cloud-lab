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

## DS9 actual review (initial attempt)

- 53075922541: evidence/frozen checks passed (2 jobs); 53075922534: status/onboarding passed; 53075922457: legacy registry regression passed (7 jobs).
- 53075922542: geometry plan passed, execution intentionally skipped (empty matrix). All observed plan bytes are identical; SHA256 c29c1fef4f4bdcea532f40aa052e3e8e23b347cefd43c0fe2519c0caa980565e.
- 53075922543: RTK native plan and actual replay passed. 16/16 official causal sparse control points, 3D RMSE 0.13928954 m, 3D relative RMSE 0.06327087 m; 5863 LioAbsolute and 1105 GNSS fixed buffered, zero association/buffer rejects. Historical stamp semantic gate retained, reference excluded during replay. No cross-dataset ranking or promotion.
- 53075922535: i2Nav plan and case gate passed, but actual replay did not start. Job 164354245617 failed after successful dependency installation on Git dubious checkout ownership inside container. This is not a data or estimator failure. Scoped per-command safe.directory fix (no wildcard, original revision checks preserved) at e21493752a1e77007cfc6edb3f4d0d5c1ba0b0e3 triggers only the i2Nav DS9 workflow; retry run 53117607866. Pending retry receipt; DS9 is not fully closed yet.

Compact original results archived at [preparation/DS9/lock.json](preparation/DS9/lock.json) with verified ZIP/member SHA256; large raw artifacts excluded; status and DS8 outcomes hashes recorded without duplicating those generated files. Final closure requires successful i2Nav actual receipt and gates; no additional experiments planned. No main changes or automatic promotion.
