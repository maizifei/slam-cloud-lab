# C0-B1 review and C0-B2 diagnostic (2026-12-22)

B1 run 50950550551 success, native job 157288578384, tape job 157288578996.
Native compact 17500269846 (exact ZIP SHA pinned in B2 request); upstream ctest
4/4 passed, 0 vs 5 native map single-state buffered factors, 2 strict
future/past association rejections, 19/20 successful native updates,
synthetic final paired delta 0.016566 m (not accuracy).
Original IMU tape raw 17502611493 (exact ZIP SHA pinned) verified actual
decoded original DB3 full IMU count 119819 and semantic SHA, 12017 short tape
samples over 60.080454144 s; 10.980864 ms maximum gap, median initial
9.809136 m/s², SI scale 1. No GNSS or reference payload read.
Actual native qualification / original tape ZIPs and C2 compact/raw + original
LIO ZIP all revalidated during B2 local preparation. Exact B1 tape receipt
and seed geometry are retained in B2 source-receipt.json.

## B2 acceptance screen

One native HF binary, four fresh processes at 1x paced genuine IMU timestamps,
540 post-approval LIO states in all arms. Same seed and engine configuration.
Map-off zero map factors; clean 54; drop 44 (10 withheld by matcher hazard);
clean-loose 54 with doubled fixed diagnostic sigma. Initial seed is a pose
of first matched packet, so derive gravity-aligned T_map_odom and use the
fifth packet's local pose at simulated approval +50ms, no backdating.
Local preflight static displacement 0.025918 m, attitude span 0.091534 deg,
median gyro norm 0.022631 rad/s, accelerometer norm std 0.004378 m/s²,
gravity discrepancy 0.062181 deg: all within predeclared engineering screen.
Startup withheld, strict 25 ms factor association on native keys, exact
source stamps, post-delivery single-state X(k) map factors, graph updates and
finite optimized/propagated states. Record actual dispatch ns, map factor
buffered/association results, trajectories, per-IMU state jump, paired
deltas and clean/drop outage/recovery. Fixed diagnostic Gaussian map sigmas
0.5m/10deg vs 1m/20deg; no covariance claim, no independent GT, no tuning
on these outputs. 0.5m/10deg per-IMU step engineering screen, not a product
requirement. Do not infer independent map accuracy from candidate agreement.
No full ROS/matcher loop or online approval latency in this fixture;
no GNSS, no ENU, no production adapter change, no profile B or C promotion.
Actual native compile/run acceptance pending CI.
