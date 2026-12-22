# C0-B2 review and C0-B3-A ROS consumer (2026-12-22)

Run 50953765409 passed all native build and upstream 4/4 tests, four real
sensor arms, and qualification. Compact 17504410360 and raw 17504021273
were downloaded and exact ZIP SHA verified; compact and raw qualification
and source-receipt bytes match. Frozen qualification retained in
[c0b2-result.json](c0b2-result.json). All arms 540 LIO factors and 540
successful optimizer updates, 11041 propagated and 540 optimized samples,
max LIO association 15.872ms, map 10.268ms; actual single-state fixed-map
factor counts 0/54/44/54. Map-off/clean/drop/loose candidate-position
agreement RMS 9.073/4.579/4.814/5.425cm; max adjacent IMU output step
2.099/2.894/5.556/2.950cm. Clean/drop first-last missing candidate span
9.174s; difference during missing span +1s RMS 2.145cm and after RMS
0.811cm, final 0.298cm. These are not independent accuracy metrics and
one short reliable-LIO interval cannot establish map/GNSS robustness.
Keep fixed diagnostic Gaussian 0.5m/10deg for continuity, not tuned sigma.

## B3-A: actual ROS2 DDS consumer over identical real sensor/candidate tape

Separate experimental ROS node; no change to existing production adapter,
no TF, no GNSS or ENU. Real IMU and LIO header ns/payload via sensor_msgs/Imu
and nav_msgs/Odometry. C0-A bridge receives original candidate/status
records, exact local state, separate approval, and simulated sensor clock;
actual DDS output pose_candidate and status feed C++ HF consumer. Consumer
does not open sensor or candidate tape or B2 trajectory (only diagnostic
config identity), accepts candidate only with matching diagnostic status,
local-state header ns, frames, fixed covariance, accepted cloud hash
receipt, time bound, monotonicity, and explicit gravity-consistent approved
seed. Startup checks use actually received pre-approval IMU/LIO, not only
a preflight summary. Fixed map factor X(k); separate lio_world alignment.
No use of twist/covariance as arbitrary estimated uncertainty. Output
geometry_msgs/PoseStamped in prior_map; no unqualified covariance or TF.
Two output topics verified by an independent ROS subscriber against native
state trace for every received stamp. DDS namespaces are isolation for the
test, NOT authenticated transport. Direct topic injection used only as
negative test. The approval and 50ms delivery are replay-controlled; no
live startup latency or real-time performance qualification.

Three independent process arms map_off/clean/drop, same verified inputs,
seed, 1x paced event order and native graph recipe as B2 (same conservative
weight). Existing C0-A bridge and strict association patch retained.
Expected 0/54/44 map factors and 540 LIO factors each; ack 12017 IMU and
581 LIO. Inject wrong frame/covariance/future/stale/duplicate and a pose
with no diagnostic status in clean, require all six rejections, no additional
native factors. Matching status is a replay diagnostic provenance check,
not cryptographic sender authentication. Exact sample and output-payload
audit; compare B3 vs B2 raw propagated/optimized at common sensor stamps,
engineering screen 0.1m/1deg RMS propagated delta to reveal scheduling or
adapter regression. Same prior continuity screen. No independent truth,
no production promotion. B2 raw prior ZIP explicitly locked, evaluator
only. Local real ZIP recovery and Python/YAML/shell syntax verified; audit
logic exercised with mock DDS receipts over historical B2 data, not a
native DDS execution. C++ compilation and actual DDS acceptance pending CI.

After B3-A passes: B3-B run actual online map matcher (with real deskewed
packets, map load, startup/search and observed latency); qualify startup
causality separately if motion before initialization. Then extend to
independent full/cross-scene reference (not candidate agreement), before
A2-C map/ENU registration and GNSS joint fusion. No profile promotion
before those gates.
