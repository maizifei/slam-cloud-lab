# Map-1-C2-B: real independent map source and recorded H baseline

C1-R1 passed actual HF fixture graph. Lock exact isolated executable; R4 and historical 17 remain untouched.
These jobs are independent development gates and run in parallel, without GNSS, official query truth, or actual real-map factor admission.

- B1: reconstruct historical startup gauge at the five-scan bootstrap, NOT the delayed registration delivery epoch. Exact old T_map_odom × T_odom_imu(bootstrap)=T_map_imu closure. Refine full SE(3) from first five real scans and independent map cloud; test ten disjoint subsequent scan IDs, keep transform fixed during validation, log separately the fits needed for diagnostic validation. Geometry gates are provisional development thresholds, not a proof of absolute registration accuracy or a new HF-world certificate.
- B2: for each of 547 historical observations, reconstruct physical tangent point-to-plane Jacobian from sealed source scan and prior map. One voxel representative, planar nearest-map normals, split by deterministic spatial blocks, separate holdout, rank gates, analytic Jacobian finite-difference check. Retain all conditional 6x6 covariance terms in mixed tangent [right body rot rad, map-frame translation m], compare independent split estimates. Values assume independent residuals and local correspondences, not calibrated error in absolute map pose. No source admission or automatic conversion to HF sigma; reference independence and cross-correlation with LIO remain unresolved. Disagreement statistic is not statistical NIS.
- B3-H: exact C1-R1 runtime, same Construction recorded 119819 IMU/5867 LIO, explicit archived 50ms LIO delivery on eligible real IMU ticks, 80ms factor delay, normalized numeric-source ROS2 bag. Physical absence of GNSS/map endpoints, exact callback and factor receipts, both absolute sources disabled. Full 1x replay. Bootstrap state witness aids later binding design but cannot serve as an in-process certificate for a different invocation. No live frontend or accuracy claim.

Next B3-M after all gates: reuse H bag fingerprints and runtime configuration (candidate estimator may change only for new map source). Establish write-once T_M_W at exact startup source epoch using same-run HF state and B1's validated T_M_O and corresponding actual LIO pose; handle delayed registration approval by keeping startup witness, not re-anchoring to delivery-time pose. Freeze anchor through entire replay. Explicitly isolate provisional covariance sensitivity from calibrated source admission. Validate full covariance representation or conservative verified reduction with frame/tangent semantics; do not silently discard cross terms. Any diagnostics use independent controls only outside runtime. B3-M actual map factor replay and paired L/H/M metrics only after source and mechanism gates; joint map+GNSS C3 remains subsequent.

## B1/B2/H first-run closeout and targeted R1

B1 passed (run 52423720094, job 162165858240); exact artifact archive
18102194222 is hash-verified and its unmodified report is saved as
`B1_CI_REPORT.json`. B2 failed before the algorithm ran on the query
artifact archive download (socket hang up). B2-R1 keeps the locked inputs
and source algorithm unchanged, uses bounded raw-archive retry, verifies
its exact SHA-256 and byte length plus normal extracted-file receipts.
No covariance is admitted on the strength of the local-only report.

H failed before bag reconstruction on an excessively strict 1e-5
source-norm assertion. Archived LIO qualified at 2e-3; actual maximum
deviation is about 1.374e-4. H-R1 checks every row against that original
contract, rejects nonfinite/invalid quaternions, explicitly normalizes the
quaternion to unit length before serialization, preserves translation,
rotation, timestamp and real IMU dispatch. No synthetic IMU tail, relaxed
graph association, GNSS or map factors. The exact same C1-R1 binary is
restored. The local all-row preflight and negative test are recorded in
`R1_NUMERIC_PREFLIGHT.json`; full CI replay remains a separate gate.

B3-M is not authorized by B1 alone: its anchor must be constructed from the
same run's HF startup pose at the source epoch, not from a delayed
registration timestamp or the H trajectory of a different invocation.
