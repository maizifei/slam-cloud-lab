# C0-B3-A acceptance and C0-B3-B1 timing diagnosis (2026-12-22)

B3-A run 50959364416 passed C++/ROS2 build, upstream tests 4/4, three arms,
actual DDS input 12017 IMU and 581 local LIO each, fixed-map factors
0/54/44, 540 LIO factors, native updates 540/543/543, all six bad map
observations rejected, exact ROS output payload roundtrip. 11041 propagation
states per arm. B2/B3-A common propagated-state position RMS delta
0.276/1.775/2.483 mm (map_off/clean/drop), angle RMS
0.001325/0.008280/0.010099 degrees. Clean/drop map consistency RMS
4.589/4.815 cm (NOT independent accuracy). Maximum adjacent propagated
position step 2.391/2.596/5.556 cm. All diagnostic acceptance gates pass.
Actual compact/raw ZIP SHA verified, qualification/source receipt exact
bytes match; complete prior qualification retained in c0b3a-result.json.
B3-A simulated approval at fifth scan +50ms and ack-controlled delivery;
no live matcher or independent accuracy. No promotion.

## Why B3-B is split

The earlier full-circle startup search took roughly 28–34s on ordinary
nominal cases, versus the **simulated 50ms** approval at B2/B3-A. With
actual original IMU/LIO data, the prior 50ms window passes the static
screen: max 0.025918m and 0.091534deg. A local illustrative calculation
using +28s instead (not the new measured search result) gives 23.9268m
max displacement and 97.4239deg max rotation from first LIO, gyro median
0.3855rad/s and acceleration-norm std 1.5332m/s². Starting HF at late map
approval with historical static zero velocity would be causally invalid.
Do not backdate the approval or publish old states as current.

Run two parallel jobs on identical immutable input identity:

1. **Tracking job**: separately preapproved nominal seed explicitly fixed
   to isolate steady tracking. C1 matcher unchanged except stream input,
   stdout header readiness and flush after each result. Same voxel,
   ICP parameters, geometry gate and accepted-only transform update.
   Real deskewed PCDs (59, prior A2-B2-A), 1x source timestamp paced.
   Worker loads target map once; no future scan file access, original
   packet directory and earlier candidate/history files denied by DAC.
   Dispatcher exposes immutable links only at each source time.
   Independent clean and drop-10 arms; same result as C2 within 1mm/0.01deg
   and exactly 59/49 geometric accepts. Actual release/completion time,
   age, worker roundtrip, queue occupancy, map load time, and late-gate
   status captured for every result. A late candidate must not become
   diagnostic pose; 250ms existing age gate, 95% post-startup acceptance
   timing screen (engineering diagnostic, not robot requirement).
   Each measured candidate and actual delivery registered in JSONL for
   delayed-factor consumer development. Gate is **evaluated** against
   recorded wall completion converted to paced sensor time, not actually
   delivered to HF or ROS. No GNSS, no covariance qualification, no
   reference accuracy. Runtime-age screen can fail with a complete
   experiment; do not promote or adjust threshold without diagnosis.
2. **Startup job**: prior map and only five startup scans available to
   unprivileged search role. Measure unchanged search and explicit guard
   approval wall time; reapprove exact locked seed. Compute earliest
   availability in source time with 5th input already available (lower
   bound, no fake 50ms), evaluate actual local movement and IMU before
   this availability from private sensor data. If still within static
   window, explicitly report eligibility only; if moving, flag
   moving-start/causal buffering policy mandatory. No HF initialization
   at backdated stamp, no promotion. This event-time lower bound omits
   actual upstream scan transport and queueing.

B3-B2 only after receipt analysis: actual delayed map measurements into
ROS/HF using exact source-stamp history rather than latest LIO stamp,
timestamp-bound association, bounded queues/age rejection, and separate
startup plan (retain local LIO, bounded sensor history, initialize using
causal velocity/pose or replay historical static initialization without
publishing until caught up; benchmark latency and resource cost). No use
of a stale static seed in a moving estimator. B3-C independent reference
accuracy/cross-scene; then A2-C map/ENU registration/GNSS and V2-08/09.

Local preflight actual B3-A compact/raw ZIP hashes, prior C2 record and
59 real pointcloud source SHA/stamps verified including drop masks.
Generated streaming C++ diff is IO only. Local Python syntax and YAML/bash
checked; actual C++ compilation/PCL timing/search run in CI. No local
PCL or real-time claims. Map recovery reuses existing verified artifact
path; no raw 10GB dataset or LIO rerun.
