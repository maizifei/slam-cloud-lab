# Run13-E3-D-D-B — native Super-LIO on the real RACECAR anomaly slice

## Scope and evidence chain

- Run13-E3-D-D-A (50253398905) passed the raw-slice gate. Reuse its exact raw sqlite bag and audit; do not fetch the 20+ GB source again.
- Check the SHA-256 of the D-D-A audit and bag, all 794 cloud frames, and 8,000 raw IMU messages (6,000 exactly matched D-A). The only changed sensor field is the LiDAR header timestamp; point payloads and raw IMU CDR remain intact. Drop only scans outside the IMU interval, and report all drops.
- The observed header is consistent with scan end, but this is a **hypothesis**, not a hardware timing contract. Existing Super-LIO VELO32 decoder takes a scan-start header plus float32 seconds; subtract the recorded last relative time per frame. The VELO32 name denotes a compatible decoder, not the Luminar's actual type. Native end-of-valid-points is checked against every output.
- Pinned upstream Super-LIO and previous instrumentation/cache recipe; no changes to core estimator or fusion policy. Reuse RTK-SLAM frontend noise/voxel defaults as smoke-test settings, not tuned RACECAR settings. Run at 0.5x in distinct ROS domains.
- D-A real Top heading held-out events used only after frontend replay, for relative-heading proxy diagnostics. No GNSS enters the frontend; no true reference-heading/pose claim. No fitted time or heading offset.

## Nominal extrinsic candidates

The dataset's [pinned README](https://github.com/linklab-uva/RACECAR_DATA/blob/2ad1d70aad72de095ec529633f64dfc7b4ffa5f7/README.md) describes a raw IMU axis conversion into car FLU. The URDF nominal LiDAR-to-IMU transform is identity rotation and [0.736, 0, 0.5908] m, but receiver-axis provenance versus URDF frame is not confirmed. Compare it directly, and alternatively compose it with Rz(+90 deg) (translation [0, 0.736, 0.5908] m); keep original IMU CDR unchanged. Neither candidate qualifies as calibration. Eigen column-major serialization matches the native parameter loader.

The leading 12 s before the D-A focus are for frontend warmup, not evidence of a stationary start. Native mean-IMU initial gravity and bias may be contaminated by motion; record first-half-second acceleration/angular-rate means and first estimated gyro bias. Do not interpret a successful transport gate as correct initialization.

## Gate and next step

At least one case must exit normally with live processes, native filter/map initialization, >50 increasing finite poses, normalized quaternions, unique frame-end association within 5 ms, >=80% focus scan coverage, and >5 m path length. These are smoke thresholds, not trajectory accuracy thresholds. Preserve both cases including unsuccessful cases and all proxy errors. Review tilt/bias, speed, gaps and the withheld Top comparison before defining a real LIO-to-HF coupling experiment. Physical calibration, independent truth, and production promotion remain false.

Source data is used solely for research evaluation under the source dataset's terms; raw data remains in the existing limited-retention artifact, not in Git or this run's derived artifact.
