# Run13-E2C: tilt-axis vs yaw-axis reference alignment walk
Inputs: successful E2B SG2 and E2B-R Campus06. RTK-SLAM B00/B10/B01/B11 3D RMSE .832/.495/1.497/.366 m; Campus06 .879/1.078/1.060/1.208 m (conditional ENU antenna reference, NOT certified truth). In Campus06 E2B-R accepted 25116 LIO + 1148 GNSS, no rejects, max LIO 24.156094ms; explicit budget verified. Prior SG2 used auto 20 ms and zero rejects. E2C shares the successful patched 25 ms absolute gate, 80 ms sensor-time delay and every fourth 200Hz IMU sample state target (50Hz) across both datasets. Preserve original measurement timestamps, no widened gate above 25ms. No production promotion.
## Experimental matrix
2x2, all initial/post-lock translation defaults [0.03,0.03,0.05]. Initial and post-lock rotational walk same in each condition. Rotational components are GTSAM tangent x/y/z (described as roll/pitch/yaw axes), not independent Euler angle observations or explicit gravity factors.
| condition | tilt axes x/y | yaw axis z |
|---|---|---|
| C00 | .005/.005 | .01 |
| C10 | .0001/.0001 | .01 |
| C01 | .005/.005 | .001 |
| C11 | .0001/.0001 | .001 |
C00 and C11 are B00 and B10 parameter controls, rerun fresh on same bag and timing configuration. Fix translation default to isolate rotational axis contributions; translation interactions under tight translation are not covered in this experiment. No search over new hyperparameters, no metric-based retries. Vertical weight OFF, same hybrid Hold and GNSS Recovery, same front-end, raw input, initialization and evaluation, native 10Hz RTK / actual 1Hz Campus. Compare effects within dataset only.
## Gates
- Same pinned logical converted message fingerprint (from prior passed SG2 E2B / Campus E2B-R), same counts; DB3 byte hash before and after new paired replay; original dataset revision/SHA verification. No cross-conversion byte equivalence claim.
- Explicit 25ms gate log and HF_DIAG_FACTOR count cross-check; zero association/buffer rejects, no buffered error >25ms or unproven gate. Actual state timestamp median/max, IMU record and header intervals recorded.
- Verify exactly intended changes in actual rendered config; complete checkpoint IDs/coverage, same origin and matched raw LIO, monotonic finite trajectories, conditional reference hypothesis/shift/holdout count and RMSE unchanged for MSN. Report 3D/XY/Z, pair contrasts and interaction, GNSS gap recovery, global/local correction, estimated reference attitude inclination and heading range during shared post-lock/gap windows (not attitude truth).
- Dedicate one runner per dataset, four full rate1 replays, 12GiB disk reserve; preserve logs on failures. Reuse patched-core cache only for identical fingerprints, no legacy adapter-only fallback.
Local verification: actual pinned renderer exercised in 1Hz and 10Hz modes; four exact parameter vectors verified; shell/YAML and Python compile checks; old successful data used as relabeled synthetic fixture solely to test analysis plumbing (not E2C measurements); exact gate, compare, quality, attitude and reference-contract scripts exercised. Full real HF build/replay pending CI. Neither dataset is an untouched holdout.
