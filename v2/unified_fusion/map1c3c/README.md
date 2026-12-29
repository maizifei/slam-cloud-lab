# Map-1-C3-C — independent sparse surveyed checkpoint accuracy

B3 (run 52466208227) passed all seven jobs. All five fresh HF replay artifacts and the paired report were downloaded, ZIP SHA-256 verified, extracted trees pinned in artifacts-lock.json, and actual HF factor logs independently recounted. B3_CI_RECEIPT.json persists the complete mechanism summary; no source, configuration or algorithm changes.

The evaluator restores the locked B3 artifacts and locked fixed fixture. It uses the previously qualified independent survey calibration (8 Seq1 fit controls, 8 disjoint Seq1 validation controls: heldout 3D RMSE 0.13131 m), official Construction Seq1/Seq2 CSVs at revision f2921a58caf5a87c1f4f73b48c6f2a5e35f92924 and exact content hashes. Seq2 controls are opened **only after** all transforms are fixed. No fitting, scale, per-arm offsets, or truth in any runtime. Evaluate at exact control timestamps with position linear interpolation, quaternion SLERP, same <=100 ms endpoint and <=150 ms bracket gate, then apply fixed IMU-to-base lever once. Check emitted LIO against the exact original source, the common pre-anchor HF gauge, independent map bindings, and fixed-ENU base exports. H uses M050's reference-free common map transform only in the evaluator, not at runtime. The native GNSS arm is converted from its first-fix ENU to shared physical ENU by WGS84 ECEF tangent-plane coordinates, then to measured UTM survey frame by the frozen local rigid bridge U_UTM_map * inverse(E_fixed_ENU_map). This is a map-local calibration, not a generic UTM projection or height-datum converter. J050/G-anchor use their own same-run anchors and the identical survey transform. No comparison depends on a query-truth fit.

All 16 checkpoints are common to all arms; 13 fall inside the 461.4 s interval without retained fixed GNSS, 11 are indoor, 2 transition, 3 outdoor, 9 IDs not used for map survey fit (not 9 independent unseen physical scenes). Two pre-gap, one post-gap (18.752688 s after first recovered fixed observation), none within first 5 s of recovery. B3 maximum step is a trajectory continuity metric, not independent position error.

## Locally evaluated diagnostics (metres)

| arm | horizontal RMSE | vertical RMSE | 3D RMSE | gap 3D RMSE |
|---|---:|---:|---:|---:|
| LIO | 0.075368 | 0.110484 | 0.133742 | 0.144478 |
| H | 0.712057 | 0.355271 | 0.795765 | 0.722825 |
| G-native | 0.500470 | 0.317718 | 0.592802 | 0.656399 |
| M050 | 0.052405 | 0.119237 | 0.130245 | 0.140399 |
| G-anchor | 0.501860 | 0.352865 | 0.613496 | 0.679415 |
| J050 | 0.049076 | 0.119977 | 0.129626 | 0.138082 |

J050 vs G-anchor 78.87% overall and 79.68% gap 3D RMSE reduction; map binding initialization is matched. J050 vs LIO 3.08% overall 3D improvement and 34.88% horizontal improvement, with 8.59% worse vertical RMSE and 9/16 lower 3D point errors; on the 9 non-fit IDs J050 0.1217m vs LIO 0.1154m. J050 vs M050 overall 0.48% 3D reduction is negligible relative to the 0.1313 m survey calibration uncertainty. No parameter promotion or statistical generalization. HF without absolute factors degrades relative to the strong recorded LIO and needs independent diagnosis, not further tuning within this evaluation. Map constraints principally restore accuracy during long GNSS gaps (vs GNSS-only HF) and improve continuity, rather than universally beating LIO. Covariances provisional; archived real point-cloud matcher observations, not a newly executed online frontend. R4, 17-sequence benchmark, HF core and default parameters remain frozen.

C3_C_LOCAL_REPORT.json contains exact transforms, source receipts, each point's residual, subgroup metrics, pairwise comparisons, prior B4 regression, export checks and recovery-step metrics. New CI independently downloads exact same artifacts and official CSVs and reproduces all local report fields within the prior absolute 1e-6 numerical tolerance. Its integrity gate does not require a particular ranking; no query evaluation is used to tune the candidate. After CI passes, prioritize online map observation producer/HF integration and separate long-gap recovery/HF-only diagnostics, with independent multi-sequence evaluation and no benchmark leakage.
