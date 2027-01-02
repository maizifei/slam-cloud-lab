# Map-5 AK / AL: real paired HF for 6 new sequences
Source run 53252788366: 10/10 success, all six native LIO gates passed.
30,209 poses; exact ordered IMU and LiDAR callbacks against published
source records. FPV2 right antenna FIX_RTK_FIXED (defined in captured schema):
parking00 358/358; campus00 271/668; campus01 0/368; transition01 0/750.
AH official-reference diagnostics are not certified true GNSS errors.

AK: 16 independent actual 1x replay jobs. Six H (LIO+IMU+HF) and six G-raw
(LIO+IMU+GNSS+HF) controls. FPV2 right NavSatFix aliases historical /rtk/fixed
but native contents/Covariance/status are unmodified and label is not fixed
certificate. LIO frame alias plus bounded quaternion normalization (same
existing MAG map replay contract); raw IMU CDR unchanged; identical common
terminal LIO exclusions; no map, reference, or hardware heading in HF.
Two FPV2 G-filtered arms: Campus00 right fixed + reported sigma_xy <=1m,
sigma_z <=5m (271 source observations); Transition01 right fixed/float +
sigma_xy <=3m and sigma_z <=5m (448 source observations). Original payload
and measurement epoch unchanged; record-time association to headerless
FixInfo <=15ms, release only once both have arrived, recorded max <=6.314ms
for all sequences. This is diagnostic, not a GNSS clock/lever calibration.
Two MAG4D G-wide arms: prior standalone 1Hz profile, weighted motion heading,
min_span 20m,min_samples 15,max_rmse 3m as predeclared weak-GNSS stress
sensitivity, no core change/promotion. H/G-raw use matched prior standalone
profile on MAG4D and recorded_2hz on FPV2, zero lever hypothesis. No forced
heading lock: zero accepted GNSS is a negative diagnostic outcome; not a
successful GNSS fusion claim. Audit actual factor and delivery logs.

AL: six dependent scoring jobs, automatically run after replay matrix.
Compare common identical LIO/IMU; pure source LIO transformed to H at first
shared pose, then single early H yaw/translation training fit to official
reference (30s or documented 60s excitation fallback), held-out score only.
No reference is supplied to HF; reference origins/independence and physical
lever/frame semantics not certified, scores diagnostic only.

Native dual antenna status has no ROS header and repeats GNSS TOW across
filter output records; heading-evidence.json preserves local source-derived
audit. No raw fix_type enumeration, time/week and heading frame/units assumed,
so no hardware heading factor until independently qualified.
Local tape plan checked against all actual native inputs for all 16 arms.
Runtime still requires GH evaluation. Preserve branch and frozen HF binaries.
