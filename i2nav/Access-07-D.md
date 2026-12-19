# Access-07-D — full Building00 HF baseline, 1x / 2x

## Gate result from Access-07-C-R

Run 50493523303: all three jobs passed. Full normalized cache recovered; 125s bundle (25,000 IMU, 1,250 LiDAR, 125 fixes per receiver) uploaded as artifact 17312365748, 275,729,638 bytes. Both consumer jobs verified its hashes. OEM7 eligible 1226/1244, F9P 1220/1244. Reported OEM7 covariance median sigmas 0.02475/0.02736/0.09388 m; F9P 1.386/1.386/2.726 m. These are reported covariance, not independent error, and status 2 is not proof of RTK fixed.
C2 120s: monitored IMU 24,000, GNSS 120, LIO 1193; 1189 LIO submissions, 63 GNSS submissions, 1305 global samples, successful motion-heading lock. On 652 common pose samples (65.1003 s), frozen initial 20s yaw+translation RMSE: LIO 0.866132 m, HF 0.126469 m. Vertical 0.855524 vs 0.115586 m. HF translation-only fit RMSE 0.121935 m (causal heading unchanged). Submission count is not a count of verified optimized factors.

## Next experiment

- Prepare one exact full D1 dataset (12442 LiDAR/248858 IMU/1244+1244 GNSS); verified full cache -> previous matching artifact -> reduced ROS1 cache -> OneDrive authenticated source recovery with pinned manifest. SHA256 verified independently by consumers. Temporary full artifact (3 days, only research-handoff, retains upstream attribution/license); best-effort cache/Artifact fallback, no permanent public dataset mirror.
- Parallel matrix 1x and 2x, same pinned HF/Super-LIO and adapter source, unchanged QR, OEM7 admission thresholds, lever arm, noise floors, causal motion heading; no truth initialization, no tuning or synthetic deprivation.
- Full runtime gates: process success, monitor coverage, LIO/HF output span and gap, heading lock within 120 s, GNSS submissions, at least 10800 common truth timestamps. Precision is diagnostic, not a pass/fail threshold.
- Preserve frozen initial 20s fit, translation-only causal-HF comparison and yaw+translation fair comparison; full global yaw diagnostics also exported. Ground truth is read only after shutdown. These are not absolute geodetic errors.
- Offline GNSS quality timeline classes: rejected by existing rule, eligible with reported horizontal sigma <=0.5 m and vertical <=1 m, eligible with elevated sigma. These thresholds are illustrative analysis bins, not a new online filter and not RTK/outage ground truth. Report contiguous bins and common-time errors by class for later Access-07-E.
- Once both rates complete, compare raw LIO/HF local and global positions at matching timestamps (interpolation only <=0.2s brackets; no rigid alignment). Record common ENU origin, coverage, RMSE/p95/max. No assumption that 2x is reproducible until comparison completes.

All Python/YAML/bash syntax checks passed; comparison script verified with a known synthetic 0.1m offset. Actual full replay and artifact handoff require Actions evidence.
