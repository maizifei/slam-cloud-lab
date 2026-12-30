# Map-3 closure / Map-4-A2-A3 independent real-source diagnostic
All seven Map-3-G / Map-4-A1 jobs succeeded (52640942299). Seven ZIP
digests were verified locally. See ROUND_REVIEW.json for actual graph
counts, independent scoring, original coverage failures, synthetic scheduler
limitations and both map-only intake receipts. ARTIFACT_LOCK.json pins
all consumed files and the completed run. No algorithm promotion.
- Balanced-26 watchdog: original native output preserved exactly, 438
  MapAbsolute / 430 in GNSS FIX gap, 467 attempts out of 562, 93.79%
  attempted-published, 40.760s longest map interval. 16 sparse controls
  XYZ RMSE 0.130446m; 2.053mm RMS trajectory difference vs same-map
  always-on. Old >=80% all-scan screen remains failed.
- Normal-priority-26 watchdog: 450 / 435 map factors, 96.36% attempted,
  80.07% of all scans, longest interval 17.334s, 0.132703m sparse XYZ RMSE,
  2.609mm same-map trajectory difference. Higher availability, no accuracy
  improvement. No universal 26% retention policy or quality claim.
- D03 independent EIL Mix/Box: full K12 valid 33154; balanced/normal 26%
  12839/24149. D04 independent outdoor_hard: full 542413; 26% 386/771,
  52% 69282/101997. 26% D04 unsuitable for this first integration comparison.
  Each individual retained map reproduced byte-exactly in CI.
- G4 synthetic tests: constant offset and slow drift can evade chord test,
  steps detected transiently, invalid/missing fixes trigger map attempts.
  Not a GNSS factor gate or natural failure detection rate.

## New work
A2 D03 and D04 independently re-acquire original verified raw sensor tapes
using the exact prior-map partner commit 45544ff46777d89a5df53c719680669c9985e8cf.
Use identical archived S3 executable/config (only native dense/world output
flags enabled, save_map false), original Jazzy image digest from previous
native job, no prior map / seed / reference / GNSS at runtime.
Record raw IMU CDR + raw-unit inventory; do not estimate a conversion
from trajectory accuracy or fill natural gaps. Reconstruct raw CustomMsg
scan-end with actual native tag/range/filter rules; check decoder against
actual ROS2 deserialization on first and every 1000th scan.
Capture every native /lio/cloud_world epoch/point count, retain first
native-received cloud per source-second (no replacement, no arbitrary
clock rewrite). Match only exact same native pose stamp, unique cloud and
pose and unique filtered raw end within 2 microseconds; no future pose
interpolation; actual filtered point count must match. Inverse world
transform uses native T_world_imu exactly, checks roundtrip. Unqualified
callbacks/bins kept in denominator. Publish no HF factors.
A3 six offline independent matching arms (dataset-specific native dependency):
D03 full, balanced-26, normal-priority-26; D04 full, balanced-52,
normal-priority-52. Same fixed one-time reference-derived known seed
with causal past high-rate pose and nominal native T_imu_lidar, no
query reference trajectory; no per-frame seed, no previous observation or HF
feedback. One fixed T_map_lio, exact same source roster/seed, frozen
K12-MS-guard thresholds. No model-parameter tuning; no success minimum
for matching. Pairwise independent comparison A3-S after corresponding
matrix. Report rejection reasons, acceptance/attempt denominator, outage
intervals and same-epoch pose differences (NOT accuracy).
A2 raw IMU scale/extrinsic uncertainty, natural D04 gap, native timestamp
duplicates, map-reference frame qualification remain explicit. A3 is
a known-seed source and matcher diagnostic; cannot claim autonomous
initialization, independent accuracy, real-time latency, or actual HF
graph integration. Actual GNSS-OFF HF paired H/M replay next only after
source/association readiness, binding policy and factor covariance reviewed.
Do not change R4, frozen 17-sequence baseline, main, partner branch or GLoc.
