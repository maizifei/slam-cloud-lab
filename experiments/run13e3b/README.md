# Run13-E3-B: real dual-antenna data source qualification (B1)

## A-R gate closed
Run 50225781090 / job 154903828465 at c497be991fcf810aedf983019f798da7bcb1f0da
success, evidence artifact 17195621079, server digest
sha256:99fac60bafc71163d76399f3b75cc4cd4e387a76f9676e8bd8a65c2158098c33.
Prior native/ROS build cache verified hit; original adapter and E2D geometry
passed. 4/4 yaw/heading/init CTests passed. Verified actual graph diagnostic:
5 association rejects, 5 invalid, 2 nonmonotonic, 1 lag rejection, 1 buffered.
Accepted t=1.151, key_time=1.160, dt=9ms, graph key=8, yaw=.1 rad,
sigma=.02 rad, Huber=3. Posterior baseline -3.50753e-35 rad, observed .1 rad,
optimized .0944824 rad, residual .0055176 rad. Synthetic graph only;
not evidence of real positioning accuracy or independent statistical errors.
No change to E2C/E2D defaults; do not use ground truth heading as input.

## Sources and choice
- RACECAR: https://github.com/linklab-uva/RACECAR_DATA
  official README declares public S3 ROS2 SQLite data, actual receiver HEADING2,
  BESTGNSSPOS, RAWIMUX, PointCloud2 and custom msg schema. Not Mid-360; useful
  first to qualify real receiver inputs. CC BY-NC 4.0: limit to noncommercial
  research qualification; obtain permission before commercial/product use.
  Pinned data format repository 2ad1d70aad72de095ec529633f64dfc7b4ffa5f7.
- MariSense: https://github.com/ORCAUBOAT/MariSense/blob/main/docs/odometry.md
  explicitly documents Mid-360 + onboard IMU + moving-baseline F9P and GpsRover.
  Actual downloadable odometry object and calibration not yet resolved; repo
  landing page download section incomplete. Heading uncertainty described in
  cm, not degrees; must resolve meaning and mode decoding with original
  receiver/driver. Do not treat cm as angular sigma or assume quality code.
- FieldSAFE: https://theailab.dk/fieldsafe/ describes ROS1 1-minute example
  and raw serial GPS/IMU, HDL-32E. Need sentence-level proof of independent
  heading, fix and uncertainty; CC BY-NC-SA 4.0. Reserve.
- i2Nav-Robot and RTK-SLAM: existing position-fusion candidates, not yet
  qualified for independent baseline heading merely by GNSS or trajectory.
  GNSS/INS truth, local_odometry, motion heading and BESTVEL are not heading inputs.

## B1 runner
List public S3 objects under RACECAR-ROS2 only, no signing credentials, parse
actual small metadata YAML, match an ego namespace/receiver with HEADING2,
BESTGNSSPOS, RAWIMUX and Luminar point cloud. Save metadata counts and exact
object identity. Prefer complete sensor sets, then smallest bag; at most two distinct bags. If only heading is available, report heading-only payload but fail the full sensor gate. Avoid full
multi-GB downloads: read SQLite with a read-only HTTP Range VFS, assert ETag,
Content-Range, byte count and timestamp-indexed query, max 192 MiB, 768
requests and 420 s per object, first 30 s of first db3 only. Run local read-only
VFS selftest before accessing network. Decode actual CDR with pinned ROS msg
definitions and standard ROS2 types. Retain aggregate evidence only, not raw
dataset or raw GNSS coordinates in repository/artifact.
Record solution status/type, raw GPS week/ms, duplicates, monotonicity,
baseline length and sigma, receiver station/source flags and header-vs-bag
offsets. Match heading and position by raw GPS epoch, ±100ms for inventory only,
not the estimator's strict 25ms association. Record fixed-heading availability
when position is not fixed if sampled; no assertion of independent errors.
Conservative candidate quality: SOL_COMPUTED + NARROW_INT + finite azimuth and
positive heading sigma <=5deg (inventory threshold only). No fabricated
baseline length and no conversion of invalid/zero timestamps. Capture LiDAR
point fields and IMU frame from actual sample.

NovAtel HEADING2 definition:
https://docs.novatel.com/OEM7/Content/Logs/HEADING2.htm
true north clockwise base-to-rover, angle/stdev in degrees; length may be
full, decimal-only, or -1 depending ALIGN model. HEADINGOFFSET can modify the
logged angle (https://docs.novatel.com/OEM7/Content/Commands/HEADINGOFFSET.htm).
Hence positive length alone does not establish a calibrated baseline, and
a raw heading solution may carry more than one receiver/antenna source.
Do not create an E3 HeadingObservation until documented ordered 3D b_I,
length semantics, source antenna, receiver offset settings, time origin,
lever arms and reference point are resolved. BESTGNSSPOS not BESTPOS/INS
is selected as raw position input; local_odometry is GNSS-derived, not
independent reference. For precision claims choose independent truth or label
conditional holdout explicitly. B1 payload gate only; calibration gate
intentionally remains false even if payload passes. If unavailable, keep
evidence and fail closed without synthetic heading on existing data.
