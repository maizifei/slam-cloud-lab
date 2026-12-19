# i2Nav-Robot cloud dataset adapter (building00)

This directory is isolated from the RTK-SLAM workflows. The dataset is public; the OAuth configuration is never included in this repository. Access-06-D restores the verified reduced ROS1 cache rather than downloading the original bag again.

## Verified source evidence (2026-12-19)

- [B1-R2](https://github.com/maizifei/slam-cloud-lab/actions/runs/50469043270): 263789 messages, 5088761492-byte ROS2 conversion, 274 sample round trips, 378.55 s conversion and readback; source timestamps preserved.
- [C1/C2/C3](https://github.com/maizifei/slam-cloud-lab/actions/runs/50469392237): 12443 lidar scans; corrected timebase minus header -242..243 ns; only scan index 0 not bracketed by IMU. GPS week 2364, SOW + 1745711982 = Unix seconds. The 244171 truth poses agreed with NAV positions and attitude within 0.000091 deg. Both GNSS receivers matched their raw text positions and time.
- [Official dataset definitions](https://github.com/i2Nav-WHU/i2Nav-Robot): the ROS bag MID360 IMU uses FRD; truth is local NED at ADIS16465. Use the published ADIS-to-MID360 matrix rather than the duplicated AT128 quaternion (difference 0.853 deg).
- Internal IMU chip offset is a vendor nominal value, not dataset-specific independently calibrated truth. Candidate antenna lever in the internal IMU FLU frame is [-0.0105510, 0.0476013, 0.2498145] m. The default LIO extrinsic maps optical LiDAR to internal IMU FLU: R=I, t=[-0.011,-0.02329,0.04412] m.

## Access-06-D

Workflow: [OneDrive-Access-06-D](../.github/workflows/onedrive-access-06-d.yml). Pushes modifying the specific workflow or adapter scripts automatically start validation; ordinary changes to unrelated SLAM files do not.

D1:
- Verify source hashes, skip the single first lidar scan which lacks IMU coverage, subtract the measured 37 s offset from CustomMsg.timebase, leave header and point offsets unchanged.
- Transform recorded IMU acceleration, gyro, available orientations and covariances from FRD to FLU. Preserve both NavSatFix observations unchanged. Missing IMU orientation is marked unavailable.
- Convert evaluation truth to ENU world / internal IMU FLU body with GPS-to-Unix time conversion and the full ADIS-to-internal-IMU pose transform. Ground truth is **evaluation only**, not an initialization input.
- Emit `i2nav_ready/bag/`, `truth_mid360_enu_flu.tum`, `truth_adis_ned_unix.tum`, `conversion.json`, `contract.json`, and `sha256.json`. Cache key includes source fingerprint and converter SHA256; independent runners verify every file hash.
- Source cache is left intact by the code. GitHub shared cache quota/eviction still applies.

D2:
- Independently restore normalized cache, build exact Livox messages at upstream commit 21445540f0d100dc86a7e6df312dd70bbdb4afdf in a ROS2 Jazzy container, perform native bag info and typed deserialization, then actual pub/sub playback for 12 s at 1x from 30 s into the bag. This is middleware verification, not an algorithm precision test.

## Next: Access-07

On D1/D2 success, run a short Super-LIO baseline using the contract and real LiDAR/IMU messages with static initialization confirmed from data, then LIO+GNSS+HF. Keep OEM7 and F9P distinct; use OEM7 as primary GNSS position candidate, preserve covariance, do not infer RTK fixed state or dual-antenna heading from NavSatFix. Derive world-frame/datum alignment explicitly (local ENU truth origin need not equal GNSS estimator origin); evaluate only within truth coverage and use no ground-truth initialization. Do not modify the existing RTK-SLAM defaults until tests justify changes.
