# Map-5 AF-R1 / AH-R1 / AJ, 2027-01-02
Prior run 53251031265: AG 3/3 actual source successes, AF 0/3 (standard ROS1
direct ros1_to_cdr conversion failed before LIO); AH 0/3 (30 ms antenna gate
had zero pairs and missing json import). The original source SHA checks and
runtime construction/RELIABLE endpoint discovery passed. No algorithm result
from AF. Do not promote failed variants or claim RTK accuracy.

New cohort: FPV2 parking00, campus00, campus01, transition01. The first has
0.118 m right-antenna reported horizontal sigma median and 178.44 s under 1 m;
native two-antenna nearest pairing at 100 ms yields 0.530 m apparent baseline
median (0.555 m P95); not calibration. Transition01 apparent distance P95
169.67 m, quality rejection required. MAG4D campus09 and circle02 have 5.117
and 3.243 m median reported sigma (no under-1m support).

AF-R1: historical C6 frozen Super-LIO revision and Ouster max_end hypothesis,
explicit standard ROS1 fields -> ROS2 native message -> CDR independent
readback for every message, first smoke actual serialized ROS1 fixtures before
build/acquisition. Preserve exact native source identities, message header
and record times, whole cloud including point time, IMU without units change,
GNSS and actual asynchronous LIO CDR. Preserve raw Microstrain nav/status,
nav/heading, nav/dual_antenna_status, fix_info, aiding_status and schemas in
a separate native status table; decode scalar diagnostics if supported.
No INS heading or GNSS enters pure LIO. No new heading factor without
hardware semantics and independence certification. Delivery/continuity gates.

AH-R1: strict 30 ms gate now records no support rather than crashes; report
100 ms and right-to-left interpolated diagnostic only, no synchronized factor.
Fetch official reference by source identity; early-only rigid yaw/translation
fit and disjoint later holdout, not formal independent truth. Actual source
antenna section locally exercised across all four qualified sequences.

AJ: two newly qualified MAG4D sequences, exact raw DB receipt and roster,
historically qualified map4Y frozen mapping-only runtime/code; raw CDR GNSS,
normalized IMU and asynchronous native LIO tape; uniform timed scans and
explicit transport/trajectory gate. Same historical IMU and extrinsic policy;
no map, reference or GNSS input to LIO. No promotion.

Next: exact accepted native tape -> paired H/G graph controls; independent
map geometry gate and source GNSS/heading qualification before joint fusion.
