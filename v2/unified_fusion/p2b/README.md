# P2-B — unified fusion runtime, compatibility first

P2-A accepted the five historical source/evidence recipes, not a compiled unified implementation. P2-B introduces an owned C++ ROS2 adapter backed by the frozen HF/GTSAM stack. Build from the checked-in package in `runtime/`; use the existing canonical `v2/algorithm/gnss_quality.h`. The three legacy fixture headers are test-only, byte-locked P2-A evidence. No candidate estimator string-patching or per-dataset executable.

## Compatibility policy

| Policy | GNSS factor rate | continuity | Hold outage | healthy state/report | Gate recovery |
|---|---:|---:|---:|---:|---|
| native_10hz | 10 Hz | 0.25 s | 0.5 s | 0.1/0.3 s | 10 samples, 0.9 s minus 1 us |
| msn_1hz_legacy | 1 Hz | 1.5 s | 1.5 s | 1.0/1.2 s | 3 samples, 2.0 s minus 1 us |

The compatibility policy is explicitly declared and checked against configured GNSS rate, never inferred from observed cadence or selected by dataset name inside C++. The runtime retains the original causal motion heading, canonical gate/covariance inflation, Hold state machine, reference alignment, factor admission and optimization. Default walk, 80 ms scheduling delay, factor association 25 ms, no Map/feedback/Tilt changes. The candidate process writes the concrete behavior profile receipt.

## P2-B1
- Compile and run fixed input comparison against the frozen legacy Gate, both 10 Hz and 1 Hz; assert exact decisions, reasons, state, sigma, covariance, anchors, and Hold results including invalid profiles. Local smoke: 60 Gate epochs for each profile passed. This is not a native HF compile.
- Build isolated legacy and unified adapter against the same frozen ROS2 Jazzy HF and Super-LIO underlay; verify the actual binary and dynamic dependency hashes and shared Gate source hash. Archive the candidate runtime and dependencies for P2-B2.
- Run RTK-SLAM construction_seq1 twice at 1x on the **same** verified normalized sensor bundle under restricted user. Exact callback receipt, no truth access, true LIO/GNSS factors, strict actual 25 ms association, no rejected factors.
- Compare common timestamp Gate decisions/weights, Hold states, submitted factor epochs, actual factor state timestamp and unaligned trajectories. Preserve P1 compatibility limits and historical RMSE gates for both arms (3D/XY/Z x LIO/HF, 16 controls, 48.22 m height hypothesis per historical policy). Report differences rather than tuning away discrepancies.
- P2-B1 PASS, run 51883059644: all 14 checks, 8,922 actual factors each arm (no rejection or >25 ms), 1,670 identical quality decisions, 7,077 identical Hold decisions, 100% trajectory overlap, global position delta RMS 1.42 mm. [Results](../P2_B1_RESULTS.json).

## P2-B2
- Replay MSN Campus06 at 1x using the exact archived unified executable and HF library identity (B1 artifact 17885509510), the 1 Hz profile and independent legacy control on the same underlay. Archive SHA256SUMS are pinned in this directory. Candidate is never recompiled. Verify all 147 linked-object hashes and executables after restore, after data setup and after playback. Both arms must pass the existing compatibility/strict factor/582-reference-epoch historical gates. MSN reference is conditional, not independent truth.
- PASS — run 51891519399, 14/14 gates. All 147 linked-object hashes match B1; 304 common Gate epochs, 6 differing state/reason epochs accepted by both, 5,820 exact Hold decisions and actual factor epochs identical. See [P2-B2 results](../P2_B2_RESULTS.json) for the covariance timing risk.
- Historical P2-B reproduction is pinned at commit 15f092afefa70349d9baba0a0c2362e75f7bd1df; the owned runtime and frozen test set below are extended in P2-C1. For exact historical runs use that revision rather than the evolving branch.

No promotion or change to main. P2-C/P2-D add profiles and contracts only after P2-B passes.
