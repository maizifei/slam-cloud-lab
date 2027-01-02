# Map-5 AC / AD / AE
Parent 53238337042: 9/9 pass. FPV2 actual G clock/lever/1m floor best 2.710m common diagnostic RMSE vs original 4.407m but worse than LIO/H. AB validates only one post-georef GNSS fix and no independent map observation during remaining 0.293s; AA MAG4D no admitted lock and disjoint rigid fits fail. Stop broad tuning on these sequences.

- AC 4 additional FPV2 raw sequences using previously locked Drive file ID/MD5/size; full compressed payload verification and bag acquisition, actual native GNSS status/covariance and LiDAR/IMU time support, original raw GNSS lossless tape. No map/reference use. Time co-availability thresholds 60s, reported horizontal sigma <=1/5/10m; do NOT certify RTK, physical covariance or geographic overlap. Preserve negative findings and explicit disk blockers. AC-M reads only small registered official calibration metadata, searching for concrete antenna/clock declarations, not inferring calibration.
- AD 2 alternate MAG4D raw database sequences, exact full payload and native status/covariance/timing. No forced FGO factors or fabricated absolute measurements.
- AE last directional controls: xy sigma floor 5m original and clock/lever hypothesis, unchanged core/candidate/25ms graph/heading policy, native payload preserved except explicit clock delta on the corrected arm, same W cohort. This is weak horizontal factor weight, not vertical-only. No production promotion.
- AE-D direct H/G trajectory comparison, 30s first outage fit vs remaining holdout; relative rigid decomposition only, not accuracy or a new reference transform.

Future joint qualification: actual stable GNSS overlap plus independent map-to-ENU/extrinsics/reference proof. No changes to Super-LIO, HF core, existing baseline or formal gates.
