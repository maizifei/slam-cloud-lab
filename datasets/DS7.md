# DS6 outcome and DS7 reviewed Benchmark routing

## DS6 actual cloud results

The four independent workflows at 6dae304d6dde08bdbeec8da92fae9bfe2aa96aed completed 11/12 jobs successfully.

| Workflow | Run | Result |
|---|---:|---|
| DS6-A | 52858001935 | 3/3; two actual native fusion replays |
| DS6-B | 52858001888 | 2/2; archived evidence and frozen fence |
| DS6-C | 52858001970 | 4/4; sampled geometry-only consumers |
| DS6-D | 52858001881 | 2/3; MAG4D both candidates passed, FPV2 coverage check failed |

All 11 compact ZIPs (including the failure receipt) were verified against GitHub SHA256; 37 selected evidence members are archived with member SHA256 under preparation/DS6. Original run receipts, not a new benchmark baseline.

### Frozen native replay
The frozen algorithm revision 042ed37914c387ba1b189786db3a2f1afbf44b94 and C00 profile were used at rate 1. Both cases pass exact independent callback delivery, heading lock, association, evaluator and reference isolation gates.

| Case | GNSS buffered | LIO buffered | Score and scope |
|---|---:|---:|---|
| RTK-SLAM construction_seq2 | 1105 | 5863 | 16/16 official causal sparse checkpoints; 3D RMSE 0.139301 m, relative 3D RMSE 0.063215 m |
| MSN-DE campus07 | 281 | 5902 | 560 samples conditional ENU antenna reference: 3D RMSE 1.817494 m; 326 fixed-associated reference samples: 0.733547 m; not independent ground truth |

No association or buffer rejections, no buffered factors outside 25 ms. RTK regenerated SQLite DB digest is not equal to the DS4 prepared DB; original locked metadata/header stamps and semantic gates passed, so do not claim byte parity. MSN matched the original DB hash. The run is C00 only and does not establish a new paired pure-LIO comparison or accuracy promotion.

### MAG4D candidate raw GNSS
| Sequence | LiDAR | IMU | GNSS raw | Valid GNSS |
|---|---:|---:|---:|---:|
| campus_day_fwd_01 | 12039 | 240805 | 1204 | 1203 |
| circle_day_fwd_rev_06 | 7631 | 152603 | 1288 | 224 |

Verified source hashes, read-only CAS restore and evaluator isolation. Raw GNSS is not qualified RTK; GNSS lever arm, reference frame and physical IMU scale remain unverified. 9.80665 is the candidate conversion input, not a calibration proof.

### Geometry consumers
Four maps and 104 sampled queries (D07 32; JEPLO 24; Koide outdoor 24; indoor 24). Finite XYZ, nondegenerate geometry, exact source artifact hashes and isolated nonprivileged readback passed. Registration readiness, reference independence and formal localization accuracy remain false.

### FPV2 failure
Locked archive/native bag decode and exact historical quality ledger passed. 984 fixes per side; 159 left and 209 right fixed candidates. Historical transport endpoint coverage check failed after source and quality checks. The DS6 receipt explicitly has data_preparation_pass=false. The retry independently reconciles exact original archive endpoint integers and digest, never a general tolerance or physical time-sync claim.

## DS7 tasks
- DS7-A: new explicit legacy execution compatibility routes; archived preparation verification plus actual callback/association gates; do not claim historical header parity for cases without such locks.
- DS7-B: archived outcome tests and frozen diff. No estimator or raw download.
- DS7-C: canonical reviewed Benchmark plan. Nine routes, four fixed workflow groups; no dispatch authorization, no dynamic subset launcher. Unqualified combinations fail closed. FPV2 route is a retry, not a verified preparation route.
- DS7-D: isolated FPV2 correction and rerun only. Preserve failed DS6 receipt and exact original source lock.
- i2Nav remains prepared but frozen native recovery not promoted: historical conversion receipt hash differs from newly reconstructed metadata; expired normalized artifact unavailable. Keep unavailable route blocked.

No changes to v2, experiments, original 17 sequence result baselines or main. Future dispatch requires explicit reviewed per-case runner support and physical qualification evidence.
