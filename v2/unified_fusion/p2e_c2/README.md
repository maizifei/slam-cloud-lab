# P2-E-C2 — independent final historical-regression review

## Actual C1-R1 closure
Run 52250419681: both jobs success, Building02 raw source and cold normalized payload exact, 18,703 LIO and 1,724 OEM7 actual buffered factors, historical six RMSE gates and sample counts. LIO 3D 25.096295 m, HF 1.236607 m vs historical 1.226768 m. All 17 distinct cases now pass same R4 runtime. Archived C1-R1 summary artifact 18039346679, all 16 prior passing rows unchanged.

## Local review and reproducible cloud audit
Downloaded 20 actual archives (17 per-case + R4 runtime + C1 and C1-R1 summaries), checked every ZIP size and SHA256 against API metadata, hashed every uncompressed member path/size/SHA256 into lock.json. Re-audited all extracted trees locally with review.py; exact output P2_E_C2_LOCAL_RESULTS.json. No replay, build, source math, QoS or parameter change. Reproduce the same result in four isolated CI jobs:
1. Runtime: exact archive, all member hashes and SHA256SUMS, 147 exact shared objects, unchanged frontend and narrow owned adapter delta; exact 16 inherited rows and Building02 replacement.
2. Native: nine cases and Campus07 three actual repeats. Validate receipt identities, strict raw/buffer proof, actual causal covariance selection trace (state/report <= observation; independently recompute actual Gate signatures and selection counts), old sample gates and repeat Gate/Hold parity. Preserve original symmetric failure explicitly.
3. i2Nav: eight cases, exact before/after binaries, all four callback tapes, strict raw/buffer proof, independently rerun actual GNSS per-epoch closure and future LIO FIFO closure from traces/logs. Only Building01's originally witnessed prehistory exception remains.
4. Aggregate: 17 unique/19 invocations, directional 102/102 and 114/114; symmetric 100/102 and 108/114, all six invocation exceptions are lower Campus07 HF 3D/XY errors. Every sequence improves 3D RMSE vs pure LIO (not necessarily each component). Actual Street02 4/4 future enqueues/releases. Compare CI output byte-for-byte to local review. Any missing/changed artifact fails closed.

## Scope and disposition
One exact R4 candidate with explicit per-profile behavior, not one set of tuning parameters:
- RTK-SLAM native_10hz, factor delay 80ms, causal_report_history.
- MSN-DE msn_1hz_legacy, factor delay 80ms, causal_report_history.
- i2Nav i2nav_1hz_legacy, zero delay, legacy_latest; paused stable endpoints and future LIO coverage. Do not silently change covariance policy.
- Strict 25ms association remains enforced, observed native max 12.769ms / i2Nav max 20.165ms.

Local independent review recommends freezing R4 as the **development** historical-regression baseline when CI reproduces the receipt. It does not promote Default/main, certify product use, claim bitwise repeatability, or qualify new datasets/map modes. See machine-readable risks. Motion-compensated global peaks: Stadtgarten02 1.547m, Campus07 1.381m (max of three), Parking00 1.027m, Stadtgarten01 1.003m; diagnostic, not an agreed product continuity criterion. Explicit engineering debt: recovery event classification, local-control vs global navigation correction behavior, i2Nav causal covariance A/B, historical RTK physical DB3/CDR unavailable, FPV2/Mag4D newer candidate/reference qualification, optional map-source world binding.

## Next gates (after independent CI success)
- P2 freeze: record immutable candidate identity and source/runtime recipe, approve 17 historical replay scope only. No main/default changes.
- P3-A (precision): reuse current 17 score evidence rather than burn another 17 full replays. In parallel qualify exact R4 against eligible FPV2 and Mag4D sensor/reference assets, keep recorded-LIO and live-LIO metrics separate, isolate datum/calibration/GT issues from algorithm effects. Recover historical diagnostic evidence and choose full paired routes only after each data gate. Report 3D/XY/Z, coverage, time support and strict association.
- Map-1-A (interfaces): separate feature path, disabled map source zero endpoints/factors, no feedback into LIO, fixed W and independently checked map/ENU bindings, map-first/GNSS-first unit contracts. Map-disabled equivalence on R4 representative original native and i2Nav profiles before joint live map factors.
- P3-Q (continuity/causality) independent diagnostic: classify correction peaks, distinguish local controller and global navigator outputs; test outage/recovery and covariance choices on a constrained i2Nav sentinel set (Building01, Street02, Parking00) without replacing frozen legacy profile or weakening association. New policy only after actual A/B evidence and repeatability gates.

Only C2 review runs now. P3/Map-1 implementation waits for the CI-confirmed development freeze; protect ongoing separate prior-map and global-relocalization tracks. No user action required.
