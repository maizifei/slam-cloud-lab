# Run13-E3-D-B — identify cause of yaw drift during heading loss

## Closed evidence from D-A
Successful run 50236855285 @ 816f969e94856e73bec2da424bd6f4931f9417d5,
real-input artifact 17199823993 (SHA256 1975ed74b9b2c7a7675e40c23c57d2853752ca11e4aab0e30a72d53918226a05),
graph artifact 17202120815 (SHA256 e0af4bf7788f7bdbdaea47fff47e5a0d8828919fe9acde8fed32eee28e8511e4).
Verified full C2 artifact 17199730427.
48 s S3 raw slice, 6000 real IMU, 48 paired HEADING2, 45 post-anchor events,
9 held-out Top proxy samples, 78 actual HF yaw factors, max association 4.526377ms.
RMS vs Top held-out relative proxy: off 1.370534deg, top_guard .463291deg,
bottom_fixed_only 73.834037deg, bottom_guard 14.988686deg.
Bottom guard accepted first two events (S3 86/87s) and four recovery events,
rejected 30; signed held-out residual rises 3.77deg at S3 90s to 25.89deg at 125s.
C2 exact anchor GPS epoch 1325618993000: Top 248.3948211669922deg Bottom
155.58985900878906deg; D-A nominal 90deg relative map yields +2.804962deg
Bottom yaw at the common gauge anchor. D-A has no optimized gyro-bias trace;
bias poisoning is a hypothesis, not yet a demonstrated root cause.

## Matrix
Retain four exact D-A controls. Reuse pinned source slices and input gate/holdout
decisions. Compare original vs one change at a time:
- bottom_relative: subtract the **observed single-epoch** Bottom relative gauge
  shift, keeping D-A gate decisions fixed (mechanism isolation, not calibration).
- bottom_tight: initial gyro-bias prior std .001 vs .1 rad/s, same mean and
  random walk; diagnostic only, not freezing bias.
- bottom_relative_tight: factorial combination.
- bottom_confirm3: nominal Bottom, require three consecutive eligible candidate
  observations (ignore withheld epochs; reject resets). Does not use holdout yaw.
- top_tight: negative control for effectiveness of healthy heading with tight prior.

Trace all actual optimized 3-axis gyro & acc bias, roll/pitch/yaw, timestamp and
each factor receipt. Compare same nine held-out epochs, fault-period signed slope,
bias evolution before/after early factors and just before recovery. Require
same original receipts and posterior within numerical tolerance, verified input
SHA256, identical gate schedules for factorial cases, exact native HF factor log
accounting and <=25ms association. No numerical improvement is presupposed.
Never promote the tight prior, empirical gauge, or confirmation count on a single
known anomaly segment. Independent physical antenna/IMU calibration and independent
truth are absent. No full Super-LIO/GNSS position fusion in this test.
