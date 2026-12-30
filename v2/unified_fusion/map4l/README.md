# Map-4L — D07 same-tape mechanism control and diagnostic map coverage
Parent: Map-4K `d9309d216c38c3f8077efacbad693673bf59ee2a`, run 52859259224.
This is an additive research branch stage, not a backend change or a baseline promotion.
R4, existing 17-sequence baseline, HF core/adapter, normal guard, 400 ms live age,
25 ms graph association, and all map/graph innovation thresholds remain frozen.

## Map-4K closeout (actual evidence)
- 8/9 jobs succeeded; H-R1 failed on equality of rebuilt raw LIO CDR fingerprints,
  before actual replay. The independently audited original Map-4J H had 8211 buffered
  LIO factors and one startup association rejection. Preserve both facts: failed
  strict gate is not a successful H-R1 replay.
- Local exact source audit: 8214 decoded LIO rows (poses, source timestamps and
  delivery/receive clocks) are equal between old H and failed rebuild; 164451 IMU
  fingerprints equal; LIO serialized digest unequal. Old raw bag not retained,
  so the historical discrepancy cannot be proven to be padding.
- K instrumented source vs J: raw normalized IMU packet+epoch hash equal and
  LIO epochs identical, but position RMS difference 0.03609 m, max 0.05746 m.
  Do not pair K maps with J H.
- D03 full-rate vs adaptive (same LIO factors 1987): attempts 75 vs 24, map
  factors 19 vs 8, nominal diagnostic RMS 1.83611 vs 1.83886 m, pure LIO 1.7476 m.
  Last-factor outage increases 58 to 84 s; adaptive is not promoted.
- D07 direct native body source 821/822 selected qualified, one tail rejection;
  body-to-world max error 0.0451 mm. Map-only source asset 1,235,821 points from
  1,804,373 raw points, frozen 0.10 m voxel, origin [450600,3951100,0].
  Source-session-only bootstrap: 264 hypotheses, 18 rank and 246 support rejects,
  no map observations. This is not a failed HF map optimization (never entered).
- Local isolated oracle exploratory checks showed query initial center outside map
  extent (4 s), entering by ~30 s, near fraction at 45 s ~0.26, at 60 s ~0.79
  but plane fraction ~0.345; ~90/120 s guard accepted for both nominal
  reference-frame hypotheses, split and next-three scans passed. At some later
  epochs high near fraction did not imply adequate planar support.
- Local 90 s one-seed bootstrap independently executed on locked actual geometry;
  both nominal reference-frame hypotheses accepted, split and all three temporal
  checks passed. Local aggregate only: `local-bootstrap-report.json`. The 90 s
  probe was selected after exploration, not independently preregistered. No query
  trajectory or numeric derived pose committed to repository.

## Parallel workflow
1. Historical audit, serialize-once full/2 s warmup H tape, seed export and full
   isolated 10 s geometry oracle start independently. Artifact locks cover exact
   archived metadata/digests and tree content; template and signed runtime are
   independently verified old locks. New tape retains actual SQLite bag bytes.
2. Once tape is available, full H and warmup H are independent 1x ROS jobs with
   fail-fast disabled, GNSS/map/anchor absent; warmup suppresses only early LIO
   prefix, not real IMU. Exact same retained CDR/delivery, no time restamping,
   no threshold relaxation. Full H accounts separately for startup rejects;
   warmup must pass original strict association audit.
3. Seed export contains one reference-derived prior pose (two nominal frame
   hypotheses). No trajectory fit or reference access after export. Bootstrap
   uses actual K12-MS geometry gate, split test and three later scans, both
   hypotheses must pass and last poses must cluster. Its anchor is derived from
   last actual geometry solution, with approval later than all validation data.
   Only then launch anchored shadow and M concurrently. Shadow produces no graph.
4. M uses raw warmup IMU/LIO CDR, one geometry-qualified prior anchor, and
   exact qualified native body clouds. Locally 727 scans are eligible, actual
   callbacks/decisions/graph receipts must still be verified. Full-rate frozen
   online producer, ack-then-hf causal feedback, GNSS absent, no prerecorded
   MAP messages, no reference trajectory; map factors are actual ROS producer
   outputs, subject to unchanged graph/innovation gates.
5. Pair full/warmup H and M with exact shared tape, callback and LIO factor
   checks, compare only common HF output epochs. Report actual factor counts,
   optimization, continuity, and diagnostic deltas, **not formal accuracy**.
   Failed strict or map admission gates retain evidence; dependent pair cannot
   pass on missing inputs.

## Guardrails
IMU SI normalization remains a g-to-SI hypothesis (9.80665 once), reference
physical frame semantics not certified, map-frame yaw/vertical/extrinsic and
covariance not physically qualified. Reference-derived anchor and isolated
oracle cannot establish independent global initialization or formal accuracy.
Never promote this diagnostic or adapt thresholds based on query reference.
