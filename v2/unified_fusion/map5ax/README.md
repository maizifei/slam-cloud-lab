# Map-5 AX / AY / AZ — map+HF startup and lightweight coverage
Previous workflow 53286757623: 14/14 jobs succeeded. Campus09 common 1097
epochs: pure LIO 3.184m, H-full 18.513m, M-full-delayed 40.408m,
H-restart 3.191m, M-restart 0.310m. Identical 212 scheduled map observations:
41 accepted with original startup, 212 accepted after the real 14s stationary
suffix. Circle02 gap180 0.198m, sparse20 0.315m. FPV2 20m heading-span not
consistently better: no further parameter sweep, no promotion.

* AX: source-record causal admission audit (6 sequences). Initial 1s low-motion
  IMU candidate (not a certified stationary condition), 0.5s arrival grace;
  if unavailable, 2s paired LIO/IMU quiet window, 0.5s stride, bounded 300s
  wait, fail closed. No reference/GT, no data arriving after each decision.
  Source and record times unchanged. This is replay eligibility, not a running
  ROS supervisor; actual future buffered replay or live startup requires
  bounded queue and publication tests.
* AY: actual archived frozen HF replay (2 independent arms). Independently
  qualify same 14s source suffix, verify exact AU H/M input and anchor.
  Remove only map factors: middle 180s or >=20s cadence, no changed CDR,
  covariance, map anchor, source samples, or HF core. Audit buffered factors,
  innovations and continuity; same AU post-anchor scoring cohort.
* AZ: isolated actual single-worker measured per-scan load, deskew, tile access,
  match and split validation (2 sequences); use locked AN diagnostic initial
  anchor, no GT after or during this test. Simulate single-server FIFO at
  recorded readiness, compare .430/.800/1.500s observation age budgets.
  Late matches may still correct matcher-only prior; no HF factors or claim
  of live end-to-end latency. Map preloading recorded separately.
* This is a diagnostic benchmark, not independent absolute truth or production
  promotion. Map/ENU physical frame and GNSS antenna/clock remain uncertified.
* No HF core or established baseline changed; no new source downloads.
