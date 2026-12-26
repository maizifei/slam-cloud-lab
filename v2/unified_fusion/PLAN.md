# Unified fusion baseline — gated integration
Base: 2d4100b3383decf802b994a4c5e7d66e152797d5 (C3-B4-D). Preserve Default; no Tilt promotion.
Sources: feature/v2-06-c6-a-fpv2-inventory and experiment/v2-benchmark-mag4d. Do not merge their runtime algorithm overlays wholesale.
## P0 — freeze
Inventory actual checkout refs, patches (including inline workflow edits), adapter source, runtime parameters, dependencies, binary and input receipts for each existing baseline track. Missing historical fingerprints remain unknown. Compare FPV2/Mag4D runtime variants separately. Gate: reviewed per-track manifest and reproducible build recipe.
## P1 — data-only integration
Import dataset contracts, access, conversion, reference, calibration, replay and evaluation assets; quarantine candidate fusion workflows/overlays. Gate: no change to existing three-track runtime recipes; data smoke tests and original baseline regression.
## P2 — unified implementation (reviewed 2026-12-26)
- P2-A: [source and historical evidence freeze](p2a/README.md), five pinned recipes, 17 exact historical cases, strict P1-D association receipt. No algorithm changes.
- P2-B: one candidate program, RTK Construction01 then MSN Campus06, reuse shared Gate while preserving explicit compatibility profiles.
- P2-C: i2Nav compatibility and separate graph association migration; Parking00 continuity, Building00/Street02 timing exceptions.
- P2-D: FPV2 2 Hz recorded candidate and Mag4D standalone diagnostic; 5 Hz synthetic only; explicit lever/reference uncertainty.
- P2-E: build once, same program and HF library, run 17 original sequences at 1x; preserve 102 RMSE checks and samples, strict 25 ms target, repeatability and continuity. No promotion.
## P3 — five-dataset benchmark
Parallel paired LIO/HF runs with matched inputs and evaluation windows; distinguish recorded LIO from live LIO. Report 3D/XY/Z RMSE, coverage, continuity, association and provenance. Existing 17 sequences retain max(0.01m,5% historical) RMSE tolerance and sample counts; retain strict association gate and known exceptions. New datasets remain diagnostic until calibration/reference/quality gates pass.
## Status
P0 and P1 representative gates complete (P1-D run 51876534970). P2-A source/evidence validation passed (run 51881247109, [receipts](P2_A_RESULTS.json)). P2-B1 passed (run 51883059644, [results](P2_B1_RESULTS.json)): native compile and full same-runner RTK paired replay, all 14 checks passed. P2-B2 submitted for MSN Campus06, using B1 artifact 17885509510 with exact executable and linked libraries required; no candidate recompilation. Full unified regression pending. P3 pending. No changes to main or existing algorithm behavior.
