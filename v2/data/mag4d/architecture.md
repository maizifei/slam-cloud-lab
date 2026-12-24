# V2-MAG4D M0-A — reuse audit

Baseline: `0da00d63e7141377ebd4a9b06ef577702afb87a0` (main). FPV2 comparison snapshot: `4f001b1b60d0d8a7c5f45327f2a4e9c605ce1e6f` (feature/v2-06-c6-a-fpv2-inventory). Read-only review of gdrive.py, inspect_source.py, normalize_candidate.py, cli.py and native runner contract. No merge or modification of FPV2 or main.

## Findings and decisions

- Reuse plugins/gdrive.py acquire unchanged for immutable size/MD5/SHA256 locks. Initial discovery and source qualification must be a separate bounded read-only interface producing locks, not weakening acquire. Existing Secret GOOGLEDRIVE_RCLONE_CONFIG and remote gdrive are candidates; verify actual scoped access first.
- FPV2 inspect_source.py contains reusable ROS1 index, ROS2 SQLite and archive parsing, but imports dataset-specific probe helpers and pins C1/C2 IDs. Extract pure format readers only after actual Mag4D format discovery; preserve original FPV2 behavior and test parity. Do not import FPV2 request validators into Mag4D.
- FPV2 normalize_candidate.py contains reusable message fingerprint/readback concepts but hardcodes Ouster 128x1024/48-byte layout, selected topics, sequence and provenance. Never reuse these assumptions for Mag4D. Separate generic decoding/serialization from dataset-specific semantics and validation.
- Existing cli.py is catalog-driven with legacy provider/recovery dispatch. Keep candidate qualification separate until proven; do not change existing executable catalog or legacy contract keys. Use explicit dependency fingerprints for candidate contracts.
- Reuse bundle normalize/verify and native runner CAS publish/restore and sensor-only view. Reference stays inaccessible to estimator. Prior map is a separately versioned qualified input, not a reference directory mount. No new dataset-specific algorithm runner.

## Gates

M1: inventory and format discovery; M2: scoped authenticated acquisition and immutable locks; M3: actual sensor clock/calibration/reference semantics; M4: normalize, readback, CAS restore, isolation and existing dataset regression; M5/M6: common runner smoke/full 1x; M7: capability-driven registration. Unknown capabilities fail closed. Same-sequence maps cannot serve as independent prior maps. No algorithm promotion.

## Isolation and integration

All Mag4D changes remain on experiment/v2-benchmark-mag4d; unique V2-MAG4D request IDs and branch-scoped workflow triggers; no shared cache writes, no main/FPV2 edits, no automatic merge. Extract shared modules in this branch only when actual reuse is established; integration is a separate reviewed task after parity tests. No raw payload, credentials or reference content in public Git. This audit is design evidence, not runtime qualification. M0-A review complete; implementation and regression gates pending.
