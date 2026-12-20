# Benchmark-3D-v1-B2: shared GNSS quality/recovery Gate

Purpose: regularize the shared GNSS quality Gate before cross-dataset algorithm comparisons without changing frozen Benchmark-3D-v1-A baselines or silently unifying different legacy recovery policies. No dataset download or ROS replay is required for this phase.

## Scope and control
- Run13 frozen SHA `042ed37914c387ba1b189786db3a2f1afbf44b94` supplies native 10 Hz RTK-SLAM gate and MSN-DE 1 Hz via `experiments/run13b/patch_rate.py`.
- i2Nav frozen SHA `b2e3378c238f8ba184e7be587a6ad7fe7a1e216f` supplies Building00 OEM7 1 Hz via `i2nav/prepare_hf_quality_adapter.py`.
- Both frozen repositories have the same original Gate header. The migration installs the shared header ONLY after the corresponding existing generator runs, into an isolated overlay. Unexpected old header hashes or adapter anchors fail closed.
- The common code retains the left-tangent covariance projection at the antenna, fallback inflation, NIS threshold 11.34486673, trusted anchor semantics, bridge budget, relative displacement test, recovery ramp and effective measurement sigma including soft recovery floor.
- Default `adapter.gnss_gate_profile=compat` preserves the exact prior policy. Explicit native_10hz, msn_1hz_legacy, i2nav_1hz_legacy and shared_1hz names are validated against configured measurement rate. shared_1hz is an **opt-in hypothesis**, an alias of the existing i2Nav policy; no claim that this is universally optimal.

| Profile | Gap s | Max step s | Relative m | Samples | Duration s | Ramp s |
|---|---:|---:|---:|---:|---:|---:|
| RTK 10 Hz | 0.5 | 0.25 | 0.30 | 10 | 0.9-1e-6 | 2 |
| MSN 1 Hz | 1.5 | 1.5 | 0.30 | 3 | 2-1e-6 | 2 |
| i2Nav 1 Hz | 1.6 | 1.6 | 0.75 | 5 | 3.9 | 5 |

The two adapter integrations still own input type, input validation, GNSS observation rate, continuity, Hold clock, initial seed/anchor call sites, and graph/association/transport semantics. We do not harmonize these in B2. Run13 raw_entry_trusted_exit Hold requires recovery mode; innovation-only cannot simply replace it. A later factorial experiment must explicitly define equivalent Hold/initialization controls, and change one mechanism at a time.

## Gates
Three independent parallel CI jobs:
1. Generate original legacy headers from pinned source using exact original scripts; verify hashes. Compare all Gate decisions, state, anchor vectors, effective sigma and prediction covariance on deterministic synthetic fixtures (normal fixes, dropout, displaced bridge, coherent residuals, recovery, ramp, invalid covariance, time boundaries, perturbations), all three quality modes. Test both generated headers' native 10 Hz branches too.
2. Compile Run13 shared overlay against its frozen ROS Jazzy HF/Super-LIO installation, then execute **new overlay executable** --self-test.
3. Compile i2Nav shared overlay against its frozen ROS Jazzy HF/Super-LIO installation, then execute **new overlay executable** --self-test.

Each job exports source revisions (where applicable), migration diff and hashes, build/self-test logs. Existing approved dependency/cache recipes are reused; the shared adapter is always rebuilt in a separate workspace. No data source credentials are used.

Pass condition: all three jobs successful. This demonstrates synthetic decision equivalence and adapter build/self-test only; recorded trajectory equivalence, association and startup reproducibility, accuracy and runtime are not yet established. B1 Campus07 repeat diagnoses must be reviewed before C. C must keep A immutable, use per-dataset compatibility profile replay first, then explicit opt-in shared settings, metrics aligned to A and receipt/integrity gates. Do not automatically launch C from completion alone.
