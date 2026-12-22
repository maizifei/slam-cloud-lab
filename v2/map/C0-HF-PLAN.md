# A2-C0: map-only absolute pose integration gate

C0-A is an executable ROS2 Jazzy transport test, not a localization or fusion
benchmark. Input is C2 audited candidate pose/status plus A2-B2-A real LIO state
stamps, all bound by exact historical ZIP SHA. A separate simulated approval
event releases only observations after the fifth startup packet. The 50 ms
synthetic delivery lag is only a clock/age fixture, not observed matcher or
startup latency. No backdated startup factors. No online map matcher, raw
lidar, IMU, GNSS, HF, or reference trajectory in the replay.

## Diagnostic interface

- record is atomic metadata (including exact decimal int64 ns, map ID/hash,
  sensor child imu, parent prior_map, quality and accepted pose).
- lio_state is a separately transported captured local LIO state with exact
  matching header stamp. No TF, interpolated or restamped pose.
- An explicit approved seed event is required; unknown, unapproved, future,
  duplicate, reordered, stale, wrong-map/frame/clock and invalid candidates
  fail closed. The fixed noise route is disabled by default.
- pose_candidate on a dedicated experimental namespace is Odometry:
  T_prior_map_imu as one atomic pose/header/covariance. Twist fields are
  placeholders and must NOT be consumed. Source hash lives in input envelope
  and corresponding status, not in Odometry. Status-only rejection cannot
  produce a pose. No publication on a production HF topic.
- Fixed diagnostic noise sigma = [0.5,0.5,0.5] m and [10,10,10] deg, ROS order
  xyz and fixed-axis rx ry rz; variances squared (0.25 m², 0.0304617 rad²).
  This is an uncalibrated smoke-test hypothesis, not an uncertainty
  estimate derived from Hessian or point-cloud agreement. No HF eligibility.
  Bounds are explicit engineering choices for this test, not validated weights.

## C0-B: next executable HF test (not dispatched by C0-A)

Inspect current adapter: local LIO unary observations are tied to
lio_world/hf_world, startup requests identity heading/position, GNSS
callback runs motion-heading lock, and the global output is conditional on
locked_ and labelled enu. Reusing that callback or relabelling its output
as a prior map without explicit initialization is invalid.

1. Pin the same HF source and build recipe; inspect exact API for
   heading/position initialization, unary pose reference frame transform,
   GTSAM tangent order, and actual factor association instrumentation.
   Use a separate experimental adapter/profile, preserving all A/v1 builds.
   Keep T_odom_imu a local absolute pose, never send propagated map state
   as a map observation. No GNSS subscriber or factor; no datum/ENU conversion.
2. Explicit map initialization from trusted seed and corresponding causal
   local pose, maintain a named T_prior_map_odom or fixed HF-world registration;
   choose the correct HF reference-frame semantics from the pinned source.
   Verify map identity and gauge, gravity consistency, no faked GNSS heading,
   covariance ROS fixed-axis to HF tangent convention (if necessary rotate
   covariance by Jacobian), and avoid duplicated information from reused LIO
   initialization. Consume only post-approval actual accepted map observations.
3. Short paired replay on the same captured LIO and original IMU inputs
   (sensor-only verified reader view), GNSS absent. LIO+IMU vs map+LIO+IMU
   using identical local tape, graph settings, and same causal timing.
   Record submitted/buffered/matched/optimized map factors, exact input
   stamp and association error, local/global trajectories and jump/recovery
   metrics. Until live startup latency is actually tested, use explicitly
   labelled replay-mode approved event and never claim online startup.
4. Exercise predeclared diagnostic noise alternatives rather than tune on
   held-out results. A conditional same-map diagnostic is not independent
   accuracy. No profile B promotion until full-window and independent
   cross-scene evidence; C remains blocked pending map/ENU registration.
