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


## C0-B1: native HF / sensor input preflight (2026-12-22)

The C0-A-R2 qualification is durable: 343/343 diagnostic candidates received,
35 startup and 35 matcher rejections, zero HF factors. Before actual sensor
replay run the two independent B1 gates. Use map as fixed world
(`fixedFrameName == worldFrameName == prior_map`); absolute map factors must
have only X(k), no optimized map-alignment key. Keep LIO observations in
`lio_world`, initialize that reference transform from the approved seed.
Both paired arms share the seed; startup is not counted as a map factor.
Isotropic ROS variance blocks become tangent rotation/translation sigmas
after square root and reorder, not a general covariance-mapping claim.
Instrument actual factor association, graph buffer insertion and graph updates;
a buffered factor alone is not an independent optimizer or accuracy verdict.

The historical LIO artifact contains stamps and poses but no validated IMU
payload. Recover the original RTK-SLAM Construction02 SQLite DB3 at the
frozen source revision, check its full size and SHA, extract only IMU and
verify the complete normalized decoded IMU semantic hash against the existing
lock. Retain only the window covering the recorded LIO, with 250 ms tail.
No new map matching, large normalized bag, GNSS or truth provider. The
short tape raw artifact has limited retention; hash/coverage receipt durable.

B1 runs a native synthetic fixed-world graph, not a ROS adapter or dataset
fusion result. B2 implements the separate experimental HF consumer over the
actual immutable sensor tapes, with exact ns delivery and one explicit start
time/approval policy. Future actual-moving-start handling requires a deliberate
gate: the native HF initializer preserves IMU gravity and sets heading/position,
but its default pre-graph state does not integrate motion while awaiting approval.
The replay must not backdate approval nor silently reset a moving robot to a
stale seed. If the original window is moving at approval, document and validate
a causal initialization/replay policy before ranking full profiles. Same
fixed-map seed on both arms, no independent accuracy claim, no promotion.

## C0-B2 (dispatched after B1 successful)
See [C0-B2 review](C0-B2-REVIEW.md), [request](a2c0b2-request.json), and actual [input receipt](c0b2-input-review.json). Real sensor tape, fixed candidates, four paired arms; native optimization and trajectory screen pending; no online matcher/ROS/independent accuracy claim.

## C0-B2 passed; C0-B3-A dispatched
See [actual B2 qualification](c0b2-result.json) and [B3-A plan](C0-B3-PLAN.md). Isolated ROS transport consumer with pacing and negative checks; B3-B actual live matcher remains pending. No promotion.

## C0-B3-A passed; B3-B1 actual timing dispatched
See [B3-A qualification](c0b3a-result.json) and [B3-B1 plan](C0-B3B-PLAN.md). Separate measured causal pointcloud tracking and full-circle search jobs. Actual age and moving-start determine B3-B2 design; no production promotion.

## C0-B3-B1 reviewed; parallel B3-B1-R and B3-B2-S

[Review, actual measurements and experimental decisions](C0-B3B1-REVIEW.md), [startup result](c0b3b1-startup-result.json), [artifact verification](c0b3b1-review.json). Search approved at measured +25.375510 s after fifth input; robot had moved 20.996 m and 97.424 deg by the earliest approval; static initialization at approval is invalid. Tracking historical regression stopped before evidence persisted. Run same-runner original/derived batch and paced clean/drop stream with evidence-before-gate (unchanged thresholds). In parallel validate local-first native HF with delayed external gauge registration, 540 LIO, 0/30 fixed map factors and paired B2 map-off equivalence. Actual startup availability lower bound, subsequent delivery simulated; no independent GT or promotion. Then measured-delivery ROS/HF integration and independent precision qualification.

## B3-B1-R and B3-B2-S passed; B3-B2-D measured receipt DDS integration

[Review](C0-B3B2-REVIEW.md), [tracking result](c0b3b1-r-result.json), [native result](c0b3b2-s-result.json), [actual timed input preflight](c0b3b2-d-input-review.json). Same-runner and historical matching equivalent; p95 <173ms, all valid post-startup <=250ms. Native local-first fixed-world graph passed; registration no reset and map_off equivalence 0.286mm RMS. Replay measured receipt timestamps over actual DDS, preserve exact bounded historical source stamps; controlled postapproval 10-map-observation blackout (original drop occurred entirely before global approval), 0/30/20 factors, 8 nonlatest associations each map arm, eight negative cases. Keep causal local and global output separate. Simultaneous live computation and independent-reference qualification still pending.

## B3-B2-D passed; B3-B2-L concurrent live map startup/matching

[Review](C0-B3B2-D-REVIEW.md), [actual D qualification](c0b3b2-d-result.json), [L sensor preflight](c0b3b2-l-input-review.json). D three arms 0/30/20 map factors, 8 nonlatest each, 8 negative cases rejected. Controlled 10.310s blackout, paired RMS .972/1.112cm, terminal .947cm. Candidate consistency only. L executes actual fifth-packet startup search and guard concurrently with local HF, approves dynamically, matches only fresh postregistration packets with first current source gravity seed and exact C1 stream, no preapproval replay. One inflight, sensor+wall age gate 250ms, actual receipt/publish/ack audit. Frontend tape replay rather than live Super-LIO, no independent reference/GNSS/promotion.


## B3-B2-L failed; B3-B2-L-R targeted exact runtime optimization

[Review](C0-B3B2-L-REVIEW.md), [failed-L measured evidence](c0b3b2-l-review.json), [real local startup preflight](c0b3b2-l-r-preflight.json). Actual concurrent search 39.170s, approval first source +43.301s, 16/16 geometry-valid fresh packets, twelve buffered native factors and four stale (75% timely). First cold-start 155.578ms; first disposition 396.702ms. Offline 30-packet EOF assertion wrongly applied to live stream, preventing final audit. Keep existing >=10/80%/95%, 250ms source/wall, 25ms association and continuity/equivalence screens. Exact clipped distance cap + same yaw rotation reuse, map prewarm before source clock without seed, first fresh postregistration deferred seed, reuse immutable registration target search tree with original C1 geometry, -O2; only stream requires >=1 at EOF, batch >=30. Deny worker checkout/results; same-runner original-O1 59-row and single-stream regression plus original yaw full-search comparison after live. Require joint runtime and numerical regression qualification. Local real startup rank and seed verified, not controlled speed comparison; PCL/DDS/graph pending CI. B3-C independent accuracy and A2-C/08/09 unchanged; no promotion.


## L-R numeric optimization proven; L-R2 ACL retry and B3-C0 independent evaluator preflight

[Review](C0-B3B2-L-R-REVIEW.md), [actual regression receipt](c0b3b2-l-r-review.json). Actual L-R original versus optimized 59 rows 0 position/status/geometry differences, angle max 6.36e-15deg, total process wall 7.759/1.519s; fit p95 137.096/32.134ms. Short single EOF passed. Live driver not reached (workspace permission preflight failed silently), no runtime or live search equivalence claim. L-R2 lock root-owned checkout 0700, log role UID and every allow/deny, restore original owner/mode; run preflight before matcher compile, repeat at live. Do not change algorithm or gates. Parallel isolated B3-C0: actual official sparse checkpoint sources and frozen Seq1 map trajectory verified. Fit only map Seq1 8 controls (4DOF no scale), 8 held-out RMSE .13131m (not query), fixed evaluator T_UTM_map, never estimator input. Short actual query has one outdoor control, none unseen/indoor; full query has 16/11/9 unseen-ID controls. Need full query paired replay with fixed evaluator map gauge; no per-arm fit or independent continuous truth claim. [Actual receipt](c0b3c-reference-local-preflight.json), [request](a2c0b3c-reference-request.json). No promotion, A2-C/08/09 retained.


## L-R2 and C0 pass; B3-C1 complete query source qualification

[CI 51000264345](https://github.com/maizifei/slam-cloud-lab/actions/runs/51000264345), [L-R2 actual qualification](c0b3b2-l-r2-result.json), [actual numerical regression](c0b3b2-l-r2-regression.json), [actual independent reference preflight](c0b3c-reference-result.json). All concurrent gates, 39/39 accepted/timely/factors; actual search 15.901s, first scan→registration 20.030s, acknowledgment p95 102.339ms. Offline same-runner regression equal; confirmed ACL UID collision fixed. C0 8 held-out map survey RMS 0.13131m; complete query 16 controls (11 indoor, 9 non-fit IDs); short has only one. [C1 plan](C0-B3C1-PLAN.md) [request](a2c0b3c1-request.json): complete sensor-only 1x LIO + dense scan-end packets + 119819 IMU tape from semantic-identical normalized bag, strictly audit delivery, pose semantics and hashes, minimum 592s. No map influence, GNSS, HF run, query fit, accuracy qualification or promotion. C2 paired full map-off vs live map-HF and fixed Seq1 evaluator gauge after source gate; no per-arm alignment. A2-C/08/09 remain.


## C1-R dependency retry

[Initial C1 51002599548](https://github.com/maizifei/slam-cloud-lab/actions/runs/51002599548) failed before any replay: 3 Python test import errors, NumPy absent. [Result](c0b3c1-first-attempt-result.json), [plan](C0-B3C1-PLAN.md). C1-R declares NumPy/SciPy/PyYAML on plan runner and preserves tests/logs; same data, source logic, gate values. Local reconstructed snapshot maps 41/41 pass; exact CI replay remains pending. No algorithm/accuracy/promotion claims. Proceed C2 only after complete source qualification.


## C1-R failed obsolete historical recovery; C1-R2 direct source

[Actual C1-R 51003710587](https://github.com/maizifei/slam-cloud-lab/actions/runs/51003710587), [failure receipt](c0b3c1-r-result.json). Plan 42 tests pass, cached underlays and diagnostic compilation pass; older A2-B1 chain rejected changed generic data contract key. Exact old/current artifact fields independently checked: same semantic lock, decoder, algorithm, map and duration/stride, distinct pinned contract keys. C1-R2 uses direct actual B2-A source 17443499748: [real local direct-prefix receipt](c0b3c1-r2-local-prefix-preflight.json), [binary/source identity](c0b3c1-r2-build-preflight.json). Current normalized data must independently pass exact raw source, calibration, full normalized semantics, exact ordered sensor delivery and historical callback prefix; no historic map or localization reference restore. See [plan](C0-B3C1-PLAN.md). No full replay or accuracy claim yet; C2 after C1 true gate.
