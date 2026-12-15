# Run13-E1 — native RTK-SLAM regression

## Decision from Run13-D

Actions 49493849619 succeeded on both full Open-sky recordings.
Common reference epochs 676/651; normal eligible-GNSS epochs 638/546.
R0/R3/R4/R5 3D RMSE in metres:
- 01: 0.217713/0.216333/0.213796/0.213113.
- 02: 0.155314/0.154101/0.154753/0.155248.
R0/R5 z RMSE 0.049835/0.042552 (01), 0.036933/0.035123 (02).
All predeclared global non-regression screens R4/R5 vs R0/R3 passed.
R3/R4/R5 GNSS submissions 658/652/652 and 588/574/574.
R4/R5 typical first factor delay after bounded natural gaps is 4 s vs R3 2 s;
all rejected quality rows were recovery-window waits, not proven false fixes.
The MSN-DE reference is conditional, not certified independent truth.

## Cross-dataset protocol

Revert to RTK-SLAM native 10 Hz estimator (do not invoke the MSN-DE 1 Hz
runtime patch). The original native constants are retained: Hold outage
0.5 s; quality max-gap 0.5 s; ten samples / 0.9 s recovery window; three
raw consecutive fixes. No tuning on RTK-SLAM results. Use the original
RTK-SLAM physical frame/extrinsic configuration and accepted RTK code 4.
Pinned source revision 8abf10110b6e41ae2c9d0a03906d1027b48b8cf8,
verify LFS SHA-256/size and prior known pins, evaluation repository pinned
to f2921a58caf5a87c1f4f73b48c6f2a5e35f92924. Source manifest for CS1
determined at pinned revision (no independent earlier SHA available locally).
All four full sequences; 87 official checkpoints. Use the official
causal online checkpoint association, no full-trajectory fitting as primary
metric. Nominal 1x replay. R0 historic tight tilt+Hold and V0 prior Run12
combined tightness/vertical strategy (pooled 0.284194 m on 87 checkpoints)
serve as controls. R2 default walk/no Hold, R3 default walk/Hold,
R4 R3+legacy quality recovery, R5 R3+hybrid quality recovery.
R1 omitted as non-promotion candidate (large recovery jumps without Hold).
Replay R0/V0 rather than reuse prior outputs; report runtime difference
and historical 87-point performance. Maintain all source/core algorithms
unchanged except the existing opt-in C5 renderer overlay. The native 10 Hz
duration and sample counts are the historical native implementation, not
the 1 Hz values fitted by the MSN-DE adapter.

## Integrity & diagnostics

- One source per runner, 2 runners concurrently at most. Preflight
  disk before download and conversion using actual selected SQLite blobs;
  12 GiB floor. Raw source deleted after successful audited conversion,
  retain one converted bag for six sequential real-time runs. All six share
  its SHA-256. 330 minute timeout (longest sequence ~26 minutes per replay).
- SG2 terminal empty suffix: preserve Run12-R2 strict documented 573
  zero-point suffix proof, 8643 valid scans. Other recordings strict decoder,
  expected counts 5878, 7286, 15795. Check actual native RTK cadence.
- Retain per-case logs, online/optimized poses, origin, factor and quality
  diagnostics, point errors, natural loss intervals, correction separated
  from physical motion. Check available pair diagnostics for R0/V0/R4/R5,
  actual submissions vs buffered factors, complete checkpoints, origin,
  LIO common replay variation; reject no coverage/integrity as valid.
- Report the historical RTK-SLAM screening margins from Run12 (2 cm/5%
  aggregate RMSE, fixed/nonfixed 2 cm, correction/local/world steps 5 cm,
  rotation 0.5 deg, factor coverage >=80%). Candidate screen flags are not
  workflow failures; no automatic promotion. Aggregate all 87 checkpoints
  with per-checkpoint pooled RMS, retain all per-sequence errors.
- RTK-SLAM is an existing development benchmark, not a pristine held-out
  dataset. This is cross-platform/dataset regression for the MSN-DE changes.
  Future controlled loss and simulated incorrect RTK observations should
  be isolated in offline replay against truth and never feed real navigation.
