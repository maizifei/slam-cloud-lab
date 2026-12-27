# GLoc-0 / GLoc-1 — standalone global relocalization qualification

Frozen parent: f9ceea0cb677dbe39b88fd71d42682efa22aba14. Scope: this directory and the dedicated workflow only. Do not merge into or trigger P2-E, Map-0, P3; no HF changes, no new factors, no new live-map feedback. Read only frozen historical artifact locks.

## Parallel first wave

| Job | Deliverable | Acceptance |
|---|---|---|
| GLoc-0A Construction | exact source/map receipt, 587 IMU-frame scan hashes, geometry-only blind pack | integrity passes, distinct mapping/query sequence; historical 1 Hz, not dense native scans or full pose GT |
| GLoc-0B public datasets | bounded actual read probes and manifest, per-source eligibility | network/byte/format evidence separated from eligibility; missing full map/query/calibration/GT stays pending |
| GLoc-1A 3D-BBS | upstream native CPU build and synthetic map-to-query SE(3) search with full yaw | time, score, timeout, pose and errors, known gravity (U1-like); CUDA not measured |
| GLoc-1B Scan Context + KISS-Matcher | upstream SC descriptor/yaw rank, author KISS quickstart + no-seed top-1 registration | rank, inliers, pose errors; native SC pairwise distance over a tiny exhaustive DB, not a production ANN |
| GLoc-1C InLiER | source-built native encoder, MINT/BEAM/Verify | backend, rank, pose or explicit rejection; no learned model |
| GLoc-1D BEVPlace++ | CPU torch/torchvision, strict author checkpoint, native network and RANSAC | checkpoint hash, descriptor retrieval, local-feature matches, 2D pose; device-only adaptation, no CUDA claims |

The synthetic smoke is functional, not a paper result or a comparison of accuracy. A negative result/timeout is retained. Model checkpoint never silently falls back to random weights. All jobs use Ubuntu 24.04, bounded time and distinct outputs; no shared mutable cache. Upstream revisions locked separately; package versions and build logs captured. Transitive native FetchContent sources may require additional locks at GLoc-1R/2. Author full official benchmark reproduction remains conditional on data access and hardware.

## Data gates

P0: Construction 01 -> 02 historical fixed fixture. Independent mapping/query; full map only for global search, light map separately. 587 archived packets; do not claim dense 10 Hz, original acquisition timing, or continuous independent GT. Strip filenames to opaque IDs, exclude all local/world poses, GNSS, old hypotheses, historical crops, timestamps, floor/height and references. Audit receipts stay evaluator-side. Only per-query XYZ and whole declared map/DB to algorithms. No ground truth, initial transformation, search area from query, or truth-created positive pairs in formal tests. Synthetic known transforms used only by scorer.

P1: JEPLO motion capture, Koide hard kidnapping/occlusion, MCD survey map & multi-session, HeLiPR cross-LiDAR, TIERS indoor MoCap. P2: i2Nav, Mag4D, FPV2: require independent map/session, calibration, time and pose semantics. Public link metadata/range samples != admitted full dataset. For each subsequent dataset require source revision or content hash, map/query provenance, native scan time/frame, extrinsics, independent GT (or explicitly sparse control points), coverage/out-of-map labels, rights, and deterministic train/dev/test split by site/session. Never use same-session query build for formal accuracy.

## GLoc-2 gate (not activated here)

Common neutral adapter inputs query XYZ and whole map (or all indexed anchors; anchor poses from mapping only). U0 unconstrained SE(3); U1 causal gravity only; U2 causal relative local odometry windows 0.5/1/2/5 s; U3 kidnapped/reset/out-of-map; X any assistance, separate. Record per-query ID, method revision, map/index hash, information mask, hypothesis SE(3)/partial DOF, top-K spatially distinct, retrieval time, verification time, refine time, total including acquisition, peak RSS/VRAM, false acceptance, unknown map rejection, timeout, pose errors/coverage. Scorer only uses truth, including failures (never filter on success). No seed transfer from synthetic or Map-0. GLoc-2 work waits on qualified environment and data; GLoc-3 HF integration waits on independent false-positive and recovery gates.
