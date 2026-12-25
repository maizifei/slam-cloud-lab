# Unified fusion baseline — gated integration
Base: 2d4100b3383decf802b994a4c5e7d66e152797d5 (C3-B4-D). Preserve Default; no Tilt promotion.
Sources: feature/v2-06-c6-a-fpv2-inventory and experiment/v2-benchmark-mag4d. Do not merge their runtime algorithm overlays wholesale.
## P0 — freeze
Inventory actual checkout refs, patches (including inline workflow edits), adapter source, runtime parameters, dependencies, binary and input receipts for each existing baseline track. Missing historical fingerprints remain unknown. Compare FPV2/Mag4D runtime variants separately. Gate: reviewed per-track manifest and reproducible build recipe.
## P1 — data-only integration
Import dataset contracts, access, conversion, reference, calibration, replay and evaluation assets; quarantine candidate fusion workflows/overlays. Gate: no change to existing three-track runtime recipes; data smoke tests and original baseline regression.
## P2 — common adapter
Explicit configurable 2 Hz RTK and standalone GNSS support, quality/covariance and initialization policies; preserve legacy defaults. Unit tests for timing, covariance, heading, factor association and isolation. No promotion without regression. Keep candidate lever and reference uncertainties explicit.
## P3 — five-dataset benchmark
Parallel paired LIO/HF runs with matched inputs and evaluation windows; distinguish recorded LIO from live LIO. Report 3D/XY/Z RMSE, coverage, continuity, association and provenance. Existing 17 sequences retain max(0.01m,5% historical) RMSE tolerance and sample counts; retain strict association gate and known exceptions. New datasets remain diagnostic until calibration/reference/quality gates pass.
## Status
P0 started; P1–P3 blocked by preceding gates. No changes to main or existing algorithm behavior.
