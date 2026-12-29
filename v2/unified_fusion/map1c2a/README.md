# Map-1-C2-A: historical real prior-map observation qualification
No estimator, no GNSS replay, no new map binding, no query truth and no formal accuracy result. This work is independent of C1-R1 and can run before its result; **it does not unblock real factor integration** until C1 actual graph pass and the admission requirements below.

- Map: Construction Seq.1 LIO cloud; query: independent Seq.2 real LiDAR packets. Lock exact prior Map-0-A archive, map hash, seed-free scan index, source frame and epoch.
- Verify 547 accepted historical matcher records against the exact LIO epochs and scan hashes, unit rotation, strict source/delivery order, delivery lag, matcher quality and geometric degeneracy surrogate.
- Historical recorded delivery is not a new live matcher timing certificate. No recorded map pose is written as a live HF measurement.
- Report covariance gaps honestly; all historical records are unqualified and have null covariance. Plane residuals and scaled geometry spectra are **not** a calibrated covariance; no fixed artificial sigma is silently assigned.
- Keep independent physical ENU registration separate from current map-to-HF-world certificate and from surveyed evaluator mapping.

## Map-1-C2-B gate after C1-R1 and C2-A
1. Establish a map-only initial binding from independent initial alignment/registration and record disjoint fit/check IDs, source map bytes, full SE(3) convention, reference/IMU extrinsic and timestamp; no query truth or ongoing fit to evaluation points. If existing archived initialization is not adequate, qualify it rather than assuming identity.
2. Qualify the matcher covariance in the correct tangent basis, frame, units and ordering; retain uncertainty and cross terms if supported, otherwise reject unsupported estimates explicitly. A declared fixed-noise sensitivity experiment is possible but remains non-qualified.
3. Replay H (HF+LIO, both absolute sources off) and M (HF+LIO+real independent matcher, GNSS physically off) with identical sensor inputs and current runtime, strict time/key support and lifecycle evidence, correction/innovation statistics and reference isolation. Add the same-input LIO-only arm, common evaluation gauge for sparse surveyed controls, repeatability and map outage/negative cases. Log unsupported/rejected observations and actual buffered factors. Historic recorded-LIO and native live same-run experiments are distinct.
4. Only after map-only mechanism and source qualification, implement C3 map + GNSS, with write-once W, certificate for ENU/map binding, source conflict/no reset and both startup orders. No promotion until comprehensive regression on frozen 17 cases and independent multi-scene evaluation.
