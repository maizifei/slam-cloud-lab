# Map-1-C3-B2 — actual recorded joint-factor smoke

B1 passed run 52458822209 / job 162282492012. The candidate and build ZIP SHA-256 digests, artifact IDs and extracted tree receipts are locked in ARTIFACT_LOCK.json. The adapter is the sole changed executable, with all 147 linked objects unchanged; eight negative startup configurations passed. This run restores that exact candidate without rebuilding it. The R4, 17-sequence baseline, prior C2 candidate, HF core and default parameters remain frozen.

The 65.79402752 s Construction prefix is selected by an a priori deterministic timing rule (not by accuracy). It has 13,161 original IMU and 638 LIO messages, 404 fixed GNSS candidates, and 39 real archived map observations. The final fix reaches the input 53.985536 ms after its source stamp, deliberately before the 80 ms processing delay; there is no artificial IMU extension. The plan is reproduced from exact source archives in CI. Baseline GNSS/map observations are serialized only once and reused byte-for-byte. No query truth is read.

| Arm | Map anchor | MapAbsolute | GNSS_fixed |
| --- | --- | --- | --- |
| J-clean | original approval tick | enabled | enabled |
| G-anchor | original approval tick | disabled | enabled |
| J-probe | delayed 405.79 ms | enabled | enabled |

Probe-only duplicate GNSS, bad frame/status/covariance, stale fix, duplicate map and duplicate anchor are additional inputs, not changes to original data. The stale fix is older than the 0.50 s support window; duplicate GNSS is within support. The delayed anchor is after the third consecutive fix, allowing the prebind queue to be exercised explicitly. B2 audits actual ROS endpoints and callback tapes, one immutable in-process map/ENU binding, WGS84 ENU conversion, conservative rotated GNSS covariance, graph key association and actual HF factor logs, map innovation gates, rejected and terminal accounting. All successful submits require corresponding buffered HF factors. The 90% GNSS and 20/39 map coverage requirements are smoke gates only, not accuracy metrics.

The map covariance (0.50 m, 0.20 rad) and GNSS ENU sigma (0.20, 0.20, 0.30 m) are provisional. GNSS quality mode is off to isolate backend mechanisms. GNSS ROS status=FIX represents the source tape's fixed status; service=0 does not assert a constellation. The source is recorded real map-matcher measurements and sensor data, not live front-end localization. No accuracy admission, production promotion, or per-arm trajectory alignments. Once all B2 arms pass, B3 runs full matched replay including H, G-native, M050, G-anchor and J050. C3-C independent checkpoint evaluation remains gated.
