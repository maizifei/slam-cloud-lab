# Run13-E3-A: independently measured GNSS antenna baseline yaw

## E2D closed (experimental feature retained, not promoted)
E2D-C successful run 50208158756 @ 8d25a99e761a3b227978957c5ae51fcedd312261,
artifact 17191408961, independently verified SHA256
552f0214e330069c0ff1ca7a0de8c72c42d226c97725fbe45d213065016e1f51, 186 files.
Four exact receipts each: 125822 HF and LIO IMU, 6291 lidar, 373 GNSS, all
6284-pose LIO files identical to historical 71693dc111e23131a54ae4945b7446af91bb36718fb5bc599a59e72e9a93796c.
31402 graph states, 6279 LIO and 287 GNSS factors, zero rejects, max
association 10.251760/4.596710ms. 35 actual walk edges each, D20/D30 35
matched creation axes, covariance reconstruction <=9.49e-20, whitened
squared residual agreement <=5.56e-17, 6 Hold/5 Recovery events. Both
historical controls pass parameter, full overlap and lifecycle regression.

| Case | Campus conditional 3D / XY / Z RMSE m | max antenna world step m |
|---|---|---:|
| D00 | .879689 / .862165 / .174716 | .189143 |
| D10 | 1.058944 / .836482 / .649354 | .183478 |
| D20 | .876830 / .860132 / .170307 | .208249 |
| D30 | 1.078937 / .860514 / .650861 | .186954 |

582 common conditional reference epochs, 326 fixed epochs, same ENU antenna
reference contract, GNSS/reference holdout .419089m. Not independent truth.
D20-D00 3D -2.86mm, D30-D10 +19.99mm. In the 199s inter-fix gap,
relative Z RMSE .1959/1.0483/.1959/1.0498m. SG2 E2D-B tight tilt improved
Z by ~35mm; Campus worsened by ~475mm. Gravity model does not remove that
discrepancy. No universal noise tuning or default promotion. E2C-R2-R2
historical SG2 C11 .494762m control 3D, .183738m world step; tighter yaw
is a useful SG2 candidate only, not an independent heading observation.
Both SG2 and Campus are development sequences; precision results not pooled.

## Scope and design decision
Use HF native scalar YawFactor (classic), not a fabricated full attitude.
HF's original classic association generic path has future fallback and creates
a robust kernel but passes plain noise to the factor. Do not change that
generic path: add isolated, opt-in GraphManager::addAuditedGnssYawFactor and
HolisticFusionClassic::addAuditedGnssYawMeasurement API. Extend only E2B-R
strict lookup for named GNSS_heading. Real 25ms association + lag check;
reject wrong frame, invalid/nonpositive sigma, future, duplicate/out-of-order.
Native YawFactor is against the pose x key; use actual Huber noise model;
do not add reference keyframes or change Hold/recovery/position/LIO factors.
Return success only if buffered (not a guarantee of later optimization).
Graph-level duplicate guard assumes one ordered heading stream per estimator.

Receiver observation contract (future source-specific decoder):
- original sensor timestamp; fixed-valid solution independently decoded;
- azimuth clockwise from true north, primary->secondary, degrees;
- 1-sigma heading uncertainty in degrees, not variance, baseline length in m;
- full calibrated ordered vector b_I between antennas in IMU frame.
Calibrate b_I using rigid extrinsics (including down-tilted Mid-360 mount);
no approximation with a constant yaw-only extrinsic. Complete R_I_H as an
orthonormal right-handed frame with its x axis equal to normalized b_I.
Convert yaw_E_H = wrap(pi/2 - azimuth_rad). Post-lock hf_world is gravity
aligned but not ENU: yaw_W_H = wrap(yaw_E_H - yaw_E_W), using the existing
fixed causal E_W yaw, never truth or future data to derive it. Reject unlocked,
invalid quality, baseline length, uncertainty, nonfinite values; sigma floor
and max configurable. Numeric gates in A are synthetic, not production tuning.
The helper is a contract test, not a real receiver parser, ROS subscriber, or
full estimator integration. Existing native factor drops constraint near
gimbal lock of H; later runtime pipeline must audit near-vertical observability.
No independence assumption between dual-antenna heading and position is
established merely by distinct message types; shared-receiver correlation
and quality/age must be reviewed in B/C.

## A acceptance (no dataset replay)
- new branch from successful E2D-C; native algorithm and earlier diagnostics
  patches pinned exactly, gravity alignment default remains local_diagonal.
- Full Jazzy HF/Super-LIO/adapter build, original adapter selftest and E2D
  geometry test. E3 patch included in cache fingerprint.
- Compile against actual installed HF, execute three pinned upstream tests
  (yaw factor, heading expression, initialization) plus E3 contract/graph test.
- Native YawFactor residual/Jacobian, compass conversion and wrap, full 3D
  baseline frame, reversal and correct pairing, invalid qualities, sigma units.
- Real GraphManager with synthetic stationary IMU states: reject future/gap/
  stale/duplicate/out-of-order/invalid samples, one buffered valid yaw, exact
  recorded timestamp association and actual optimized posterior differs
  from no-heading control toward target. Test parser gates status counts and
  accepted factor metadata. No synthetic heading for real datasets.
- A tests don't establish asynchronous subscriber scheduling, stationary
  dual-antenna initialization, real accuracy, or safe calibration thresholds.

## Next gates
B: qualify a real public dual-antenna dataset, raw baseline azimuth from
documented source (not course-over-ground/derived LIO/GT), quality and sigma,
sensor time synchronization, antenna direction/vector and independently
defined reference point; prove accessible via runner and conversion coverage.
C: opt-in ROS heading decoder/queue preserving 80ms delay and 25ms actual
association, validated alongside position, live optimizer factor audit and
same-input matrix yaw off/on. Include true heading availability during
position degradation; test validity/ambiguity and correlation assumptions.
D: evaluate native stationary heading+position initialization and indoor/
outdoor transition separately, plus held-out data. No production promotion
until genuine dual-antenna observations and independent evaluation support it.

Local preflight: patch exact anchors applied on the previously successful
Campus06 HF patch snapshot, Python compile and workflow YAML/shell syntax.
Full C++ build and graph test intentionally deferred to GitHub Actions.
