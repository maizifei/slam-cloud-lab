# Mag4D benchmark — branch qualification handoff

Status: branch-qualified diagnostic benchmark; no automatic promotion or merge.
Branch: experiment/v2-benchmark-mag4d. Base: 0da00d63e7141377ebd4a9b06ef577702afb87a0.

## Entry points
- Official dataset: https://mag4d-dataset.github.io/Mag4d-Dataset/
- Paper: https://arxiv.org/pdf/2607.21986
- Drive root: https://drive.google.com/drive/folders/1YgUxenHZjgz9bjAwdhSYjNauoHeONKDN
- Provider: existing gdrive-rclone, remote gdrive, directory IROS26_Mag4D, secret GOOGLEDRIVE_RCLONE_CONFIG. Never commit credentials or raw data.
- Inventory: inventory.json and sequence-catalog.json (14 sequences). Only Library, Campus day fwd 01 and Circle day fwd rev 06 have representative qualification.
- Contracts: dataset-spec.json, calibration-source.json, sensor-contract.json, reference-contract.json.
- Locks: m2b-request.json, expansion-lock.json, reference-map-lock.json. Campus reference lock is currently inline in qualification workflows; consolidate before public registration.
- Qualification: final-qualification.json, track-registration.json, fusion-baseline.json, qualification-ledger.json.

## Execution and data flow
Locked source -> candidate normalizer -> common bundle verify -> native CAS publish/restore -> read-only consumer view -> nonprivileged estimator -> private offline evaluator. Reference is never in consumer view. Only aggregate evidence is uploaded.

Library uses contract_bundle.py; Campus/Circle use gnss_bundle.py. LIO consumes only LiDAR and IMU; fusion additionally consumes standalone GNSS. IMU g -> SI factor 9.80665; LiDAR PointCloud2 point_step 26, absolute epoch ns float64 point time, scan-start header; replay converts to sorted Livox CustomMsg offsets. Calibration uses published T_imu_lidar, not independently measured. GNSS is not RTK; no heading factor; unknown antenna lever arm, zero only for diagnostics. Reference is RKO-LIO refined by ICP against HD map, not independent sensor truth; pose origin, CRS and height datum unresolved.

## Requests
Historical executable qualification examples:
- ../../requests/V2-MAG4D-M8-C3-B.json (LIO, three sequences)
- ../../requests/V2-MAG4D-M8-C2-R1.json (fusion, two sequences)
- ../../requests/V2-MAG4D-M8-C3-A.json (plan-only discovery)
Use resolve_tracks.py for mixed plan-only discovery, resolve_execute.py for qualified fusion plan, resolve_lio_execution.py for LIO qualification. These are branch-local adapters. Existing workflow triggers are exact request paths, NOT a general reusable dispatch service. Do not edit historical requests. A new execution currently requires a new immutable request and matching workflow trigger; public generic dispatch remains pending.

## Evidence
| Stage | Run |
|---|---|
| Source and sensor qualification | 51578862266, 51580004740 |
| Library LIO | 51587707263 |
| Library common bundle | 51599497613 |
| GNSS bundle | 51731773574 |
| Fusion baseline repetitions | 51724711067, 51732653254, 51741111743 |
| Mixed planning | 51748979773 |
| Standalone LIO native | 51749338030 |
| Core regression | 51754619136 |

Run URL: https://github.com/maizifei/slam-cloud-lab/actions/runs/<run-id>. Artifacts expire; durable aggregate records are in the JSON files above.

## Limitations and integration
Campus LIO raw quaternion quality gate fails; diagnostic metrics only. HF ATE varies substantially across repetitions and is worse than LIO in observed runs. Circle rejects heading lock and submits no GNSS factors. Fixed-scale SE3 position alignment is not absolute geographic accuracy. Relative displacement is not full SE3 RPE. No LIVO, magnetic or map localization qualification. Remaining eleven sequences are inventory only.
Public integration must introduce a generic qualified recipe registry and request dispatch without changing legacy frozen recipe digests, preserve provider and bundle contracts, pin transitive build dependencies, classify evaluator exit codes strictly, and run cross-dataset contract-key and runtime regressions. Coordinate with FPV2 and other branches before merge. M8-D1 only establishes unchanged core and semantic fingerprint tests, not all legacy contract keys recomputed.
