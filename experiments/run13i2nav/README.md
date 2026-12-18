# Run13-i2Nav P0 — source qualification (2026-12-18)

Upstream i2Nav-WHU/i2Nav-Robot revision 2ffdca6d56e6432d4daf27c070e570171548f32d.
Official sequence_detail/i2nav_robot.json and sha256sum/sha256sum.json.
Primary sensor subset: ROS1 /livox/mid360/points (CustomMsg, 10Hz),
/livox/mid360/imu (Imu, 200Hz), /novatel/oem7/fix (NavSatFix, 1Hz).
OEM719 RTK only; F9P is SPP, optional diagnostic. No independent dual-antenna
heading observation established; do not label as RP4 heading evidence.

First-wave priority: building00 (1201s,1673m,GNSS-degenerated outdoors,MM/INS),
parking00 (1141s,1583m,indoor/outdoor,MM/INS), street00 (1380s,1668m,
dynamic outdoors,GNSS/INS). Verify actual fixed availability and gap durations
from raw messages/sidecars, not inferred from scene. If limited bandwidth,
building00 alone first. Next building01 (MM/INS indoor/outdoor) and playground00
(structureless, GNSS/INS). parking01/02 no GNSS; frontend-only branch.
Original bag SHA256:
  building00.bag 700ad92d3c856b7ac9c6b0a79d2553bba1144a6dd3b688ad35f3cd77f20e80cb
  parking00.bag 83a2101058b3a3ff4400d4cfc2bd3d48ed97714738c0734aa6d65dc29a7ce6ea
  street00.bag fcc12aa908224c0a2aaadc237bd7e8270281e41bef94babe00c5396521c9745a

Public bounded HTTP probe Actions 50331610188: Baidu public link HTTP 200
HTML extraction-code page, verification marker, no selected sequences;
OneDrive share HTTP 200 HTML, no selected sequence listings; anonymous
public metadata HTTP 401 unauthenticated. No bag bytes verified, no
credentials used. Do not infer that browser/client manual download is
impossible. Request accessible mirror from user (prefer individual files
or raw-topic-filtered bags on Hugging Face/Drive, after confirming license
and redistribution permission). No full archive download. Keep an academic
research-only use constraint from upstream. User may filter ROS1 bag to
three exact topics preserving payload/stamps; explicit derived SHA256 and
source hash if available. Upload *_groundtruth.nav, *_trajectory.csv,
*_OEM7_GNSS.pos, *_MID360_IMU.txt; optional F9P/ADIS IMU sidecars.

P1 before any estimator run: audit ROS1 message types, exact receipt stamps,
GNSS covariance and real RTK status semantics; no guessed Fixed status
mapping; GPS SOW to UNIX via bag GPS week, 18s leap offset as documented.
Truth at ADIS16465 origin, NED pose -> ENU and evaluate same antenna/body
point via calibrated lever arms and orientation. The official calibration.yaml
has inconsistent Mid360 rotation quaternion vs matrix: use neither blindly;
verify baseline configs, frame conventions and static gravity; MID360 IMU
published FRD whereas points use sensor frame; explicit FRD/FLU rotation
and internal IMU/point-center transform. No whole-trajectory GT alignment
for absolute metrics. Outdoor GNSS/INS truth may correlate with OEM719;
MM/INS uses same environment AT128 separate lidar plus navigation-grade IMU
so preferable for outage/recovery. Official position/attitude nominal
0.02m/0.01deg not independently certified per epoch. 
P2 only after source/input gate: replay one baseline on building00 then parallel
three sequences 1x native 1Hz, exact receipts and association gates; frozen
C00/C01 and surviving RP3 policy only if qualified. Report absolute ENU and
within-gap relative 3D/XY/Z, orientation, fixed availability/gap/recovery
continuity, global corrections and actual accepted/trusted latency. Distinct
LIO-only control, truth leakage forbidden; no automatic promotion.
