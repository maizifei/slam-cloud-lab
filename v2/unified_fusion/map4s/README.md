# Map-4S — independent Stadtgarten actual source and query replay

## R closeout (run 52949292574)
All ten jobs succeeded. The 10 artifact ZIPs were downloaded and checked against their immutable digests; extracted trees are locked in ARTIFACT_LOCK.json. The compact real CI evidence is persisted in evidence/.
- Construction full / normal-priority-26: all 562 exact CDR scan payloads and all prior geometry dispositions reproduced, 547 / 543 accepted, 15 rank / 17 rank + 2 split rejects. Extra support-only recovery adds zero on either map; close radius-transfer extension (no rank/split relaxation).
- D07 727 common epochs, nominal reference-as-IMU full/blackout/adaptive 3D RMS 0.08416/0.08441/0.08440 m (uncertified reference/calibration, no formal score). The 30 s controlled blackout reentry passed; adaptive outage gate failed, keep full-rate diagnosis. GNSS standalone 10s chord difference 8.448m RMS; leave GNSS disabled for D07.
- D04 21 GLoc queries (19 natural loss, 2 healthy), 63 exact causal relative clouds, absent absolute seeds and references. This proves the handoff, not relocalization.
- Stadtgarten source Seq1 exact remote LFS SHA, 30,263,574,528 bytes, and query Seq2 16,793,665,536 bytes. Official survey: 36 source (18 fit/18 heldout, both horizontal rank 2), 19 query. Common point IDs 19, max coordinate difference 137.575m: never use IDs as cross-sequence map correspondences. R verifies metadata only, not actual payload or overlap.

Construction paired archive reduction (not a new native replay, sparse checkpoints, no formal promotion):
| arm | xyz RMS all 16 (m) | xyz RMS 13 in fixed gap (m) |
|---|---:|---:|
| LIO | 0.133742 | 0.144478 |
| H | 0.795854 | 0.722944 |
| G-native | 0.592802 | 0.656399 |
| G-anchor | 0.613496 | 0.679415 |
| M-live K12 | 0.133475 | 0.143917 |
| M-recorded | 0.130188 | 0.140375 |
| F-full | 0.129757 | 0.138333 |
| F-N26 | 0.132605 | 0.141533 |

F-full/F-N26 actual graph 5864 LIO, 1117 GNSS, 547/543 map factors. All sparse metrics use common controls, but not every historical arm has identical startup protocol. The near-baseline full/26% scores do not establish general benefit or superior performance; source-control spatial coverage and independent query validation remain important.

## Execution
Five independent initial jobs: two full native source/query replays at 1x, Construction archived ablation metrics, two fixed-only receiver timeline screenings; three downstream jobs: source-only static map build, independent source-only GNSS and survey georeferences (parallel), then query overlap from qualified source GNSS-ENU and query observed fixed GNSS seed diagnostics. The heavy native runs reuse an exact prior source diagnostic build and the historical C3-A1 qualified normalization:
- Seq1 15795 lidar / 320460 IMU / 8720 fixed GNSS emitted; Seq2 8643 / 175191 / 3541. Seq2 terminal empty 573, no interior invalid frame; prior decoder audit may access query checkpoint timing only to classify the terminal invalid tail. Neither geometry nor mapping replay has query reference access. Preserve no GNSS/Map/HF in native capture; GNSS sidecar is measurements, not reference trajectory.
- Each full native job verifies raw source SHA/size, exact historical counts/metadata and terminal qualification, prepared original CDR digest, exact sensor callback header sequences, association, gap, duration, atomic native deskewed IMU-frame scan/pose packets. Fresh normalized DB byte equality is reported separately; original source and contract are locked. No claim cross-run payload equivalence merely from header equality.
- New site uses historically frozen mapping-mode config with only dormant relocation init zeroed, no map updates/relocation/graph feedback. Build/ABI receipts recorded, algorithm sources pinned; ROS container pinned to previous C3 image. Existing baseline files untouched. Capture output limited to measurement tapes, sampled sensor clouds and LIO pose; survey/reference files excluded from runtime and tape. Exact reference/sidecar hashes preserved.
- Source map constructed exclusively from all sampled Seq1 deskewed cloud/pose pairs, deterministic 0.25m voxel centroids, no loop closure, not production map or proof of cross-session overlap. Source GNSS ENU fit first chronological 60% associated fixed observations; heldout remaining 40% (same 0.25/0.30m XYZ gate as Construction). Source survey uses R's exact 18+18 partition and calibrated base lever, no cross-session control-ID matching, no query use in source georeference. Source GNSS/survey independently screened; no claim survey or GNSS covariance calibration from fit alone.
- Query overlap only if source GNSS georef passes. Query measured sidecar first 20s fixed window: 15s training, 5s withheld, consistency/motion gate; no reference, no query trajectory truth fitting or runtime map admission. 48 deterministic post-seed scan probes with unchanged Construction K12-MS-guard. This is offline shadow geometry; not qualified actual receiver delivery timing, global relocalization, or new HF graph. Negative qualification is an informative report, not permission to relax gates.

Local preflight: all archive digests + extracted tree locks; both qualified normalization contract patches applied successfully to copies of current catalog/normalizer; frozen map configuration and QoS content hash verified; actual Construction archive metric consolidation and synthetic rigid-transform, voxel/PCD and bounded interpolation passed. ROS/native builds and fresh raw replay require Actions and are pending at commit; source and query jobs may independently fail or report negative qualification. Do not promote. R4 and frozen 17-sequence baseline remain unchanged.
