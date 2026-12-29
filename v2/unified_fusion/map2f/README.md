# Map-2-C2-C-R2 / Map-3-A / Map-2-C2-D-R1

## Completed run 52518588448

All four native Map-only HF replays, two guard stress shards and merge,
both cross-scene diagnostics and independent cross-scene scores succeeded.
All four native sparse scorers failed at the same overly strict single
element anchor-matrix comparison. Artifact ZIP SHA-256 and extracted
member receipts verified locally. No new native replay is needed for
C2-C-R2.

The baseline and candidate anchor CDR fingerprints are identical and
their received anchor CSV rows, source timestamp and capture bracket
are identical. The captured HF-state numerical difference explains the
entire transform difference: recomposition O * inv(C) agrees with each
bound SE(3) to floating-point precision. Physical difference ~13.5 um
and ~0.000542 degrees; full-trajectory sensitivity to common versus
per-run binding <=0.521 mm. R2 rejects changed anchor measurements,
brackets, nonrigid matrices, incorrect composition, or physical
numerical delta above 0.1 mm / 0.001 degrees. Retains raw pre-anchor
gauge and pairing checks. No query alignment or fit. Local R2 evaluator
passed all four arms using exact frozen artifacts; cloud independent
reproduction pending. See R1_LOCAL_REVIEW.json.

Map-only factor counts K12 265, K6 413, K12-K6-guard 370, MS12-6
548, guard 547. All 5864 LIO, zero GNSS. Guard retains all 265 accepted
K12 poses exactly, rejects all original 15 rank failures, recovers
282 support failures. 1094/1094 small-probe acceptances, 32/32 gross
seed challenges rejected; actual 1x source-age max 155.65 ms
(no 400 ms deadline rejection). Native guard 3D 0.13065 m, MS12-6
0.13042 m versus LIO 0.13374 m, H 0.79585 m, K12 0.13347 m over
16 sparse controls; not continuous GT, not broad accuracy admission.
Prefer guard for joint experiment, retaining faster MS12-6 comparator.
Do not tune covariance from these small RMSE differences.

## Parallel workflow

1. Four independent C2-C-R2 evaluator jobs reuse approved map-only
   evidence. No native replay repeated.
2. Map-3-A1: 3 independent live online matcher arms K12 / MS12-6 /
   K12-MS-guard. Each preserves the exact Map-2-B1 IMU, LIO, scan and
   anchor CDR and delivery timestamps, merging the original 1124
   clean GNSS fixes from B3 G-anchor *input* bag (not reserialized),
   GNSS fingerprint verified exact. Old G-anchor anchor CDR differs
   from Map-2 live anchor CDR, but decoded pose and source/delivery
   time are identical; preserve the live bytes. No recorded map
   observation is present. Keep validated original runtime,
   provisional sigma 0.50 m / 0.20 rad and [0.20,0.20,0.30] m GNSS,
   native joint fixed-map/ENU binding, recovery and queue policies.
   Map producer is unchanged apart from enabling GNSS endpoint checks
   and recording/publishing its exact serialized output; no backend
   feedback. Actual map/ GNSS factor buffer, source association,
   covariance, innovation, recovery, queue and terminal receipts
   audited independently; coverage gate reported separately.
   Each successful arm automatically runs its independent 16-control
   Map-3-A2 score. Baseline H, pure LIO, G-native, G-anchor, J050,
   original live K12 and recorded map results remain immutable.
   Ground truth is not available to replay. Local preflight verified
   original CDR and exact config change; ROS runtime not locally
   available; full native qualification pending CI.
3. D03/D04 independent D-R1 diagnostics:
   prior raw rigid D03 (EIL_Box) all five methods 0/54, mostly support
   or rank; D04 outdoor hard 29/51 guard and MS12-6, matched-only xyz
   RMSE 0.0679/0.0634 m, guard P95 483.5 ms (offline, 1 Hz).
   Investigate support/planarity/rank with same frozen 1 Hz roster,
   seed and causal external LIO, compensate point offsets with
   *past-only* constant body twist from two delivered poses, max
   source history gap 150 ms and min 10 ms, velocity and offset
   diagnostic bounds (10 m/s, 180 degrees/s, 200 ms), fail back to
   rigid rather than invent unavailable motion. No reference in
   geometry runtime; scorer sees locked previous header-rigid score
   and exact reference epochs. Approximate compensation (not qualified
   native deskew), no HF / formal accuracy / global relocalization.
   No geometry gate/covariance relaxation.

Nine initial independent jobs and five per-arm/per-scene scoring
dependencies. Only new experiment files; no R4, 17-sequence benchmark,
production algorithm, or other branch modification.
