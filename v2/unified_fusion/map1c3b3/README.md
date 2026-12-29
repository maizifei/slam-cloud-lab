# Map-1-C3-B3 — full matched Construction replay

B2 run 52463138049 passed all five jobs. B2_CI_RECEIPT.json records archive verification, independent actual HF factor-log counts (635 LIO, 401 GNSS each; 39 map for both J arms), exact callback/input pairing, delay/duplicate/rejection checks, and paired output difference. The B1 binary and linked objects are reused, not rebuilt. R4, the 17-sequence benchmark, HF core, existing C2 candidate and default parameters remain frozen.

Full deterministic plan: 599.094314496 s, 119819 raw IMU, 5867 LIO, 1124 fixed GNSS candidates and 547 archived real map-matcher poses. The longest interval between fixed GNSS observations is 461.4 s with 437 map poses inside. A distance discontinuity also triggers recovery at source index 856 (2.1097 m between consecutive fixes). Six observations wait under the existing three-consecutive-fix rule. Of 1118 admitted candidates, one terminal fix has only 54.272512 ms of real IMU support, leaving at most 1117 eligible for joint submission. No tail extensions/restamping or invented measurements.

| Control | HF runtime | Absolute sources | Gauge initialization |
|---|---|---|---|
| LIO | no; exact recorded received LIO trajectory | none | original LIO frame |
| H | yes | none | HF local world |
| G-native | yes | GNSS only | original GNSS motion-heading lock, first-fix ENU |
| M050 | yes | map only | same-run approved map anchor |
| G-anchor | yes | GNSS only | same-run approved fixed map/ENU anchor |
| J050 | yes | GNSS + map | same-run approved fixed map/ENU anchor |

One common preparation generates shared GNSS and map CDR just once, reuses exact raw IMU/LIO CDR from the earlier source-verified bag and filters the resulting full tape to the required topics. Each actual HF arm independently replays at 1x. The prep uploads each arm separately to reduce repeated artifact transfer. Preserve 0.50 m / 0.20 rad map sigma and [0.20,0.20,0.30] m GNSS sigma, frozen lever arms, 80 ms factor delay, GNSS quality off. Missing fixed observations are a naturally occurring sidecar gap, not an injected dropout or claim that the receiver emitted no data.

Audit actual ROS callbacks, topic isolation, same-run one-time anchor binding, original timestamps, GNSS/MapAbsolute HF buffered factor receipts (and raw GNSS/LIO association receipts), covariance/innovation checks, six recovery-wait epochs, no factors in the fixed gap, post-gap eligible first submission, terminal accounting. The native control retains its legacy first-fix ENU/motion-heading initialization and its native aggregate terminal queue count; there is no individual native terminal lifecycle trace, unlike the joint candidate. The map-only regression must preserve 547/547 submitted factors and H/LIO replay must preserve 5864/5867 factors. J050 requires at least 90% overall/inside-gap map factor coverage; joint GNSS requires at least 98% of the 1117 time-eligible candidates, with exact reason/reconciliation for all outcomes. These are mechanism gates, not accuracy thresholds.

Export actual global output epochs in a common fixed physical ENU at base_center, checking the actual output lever transform first; native ENU is converted by WGS84 ECEF tangent-plane coordinate change, not trajectory alignment. Map-only offline output uses the in-process map binding and fixed source map georeference only after anchor approval; this is an evaluation export, not a native runtime ENU topic. H and pure LIO retain separate raw frame trajectories; no query fit or fabricated absolute alignment. Compare J050 against G-anchor, M050 and G-native before/during/after the long gap, plus first 5 s of recovery, and all HF arms against local H. These differences are not ground-truth errors. C3-C independent sparse checkpoint precision evaluation is deliberately gated on full B3 integration evidence. No production or covariance admission, and no live point-cloud frontend re-run.
