# Run11 — Recovery / alignment Hold decoupling

## Phase A (completed offline)
Source: Run10 workflow 48682752209, artifact 16483607711, SHA256
7e3147d502a07f5b789101283b9b8b2540e4655994b178b6d8df23bbe3b4c8a8.
Reproduce with `python scripts/analyze_run10_forensics.py /path/to/evidence/run10`
(numpy/pandas/scipy). Source times are sensor time relative to first RTK.

Construction Seq2 (1x): C0 Hold starts 112.579923 s, ends 573.631456 s;
C2 starts 110.544056 s, ends 574.551447 s. C2 rejected 18 eligible fixes
at 110.1–112.0s before the 112.1–573.4s outage. C2−C0 height difference
11.62 cm at MS0011 (162.36s), decomposed into 1.37cm alignment rotation,
10.41cm alignment translation, 0.02cm ENU initialization shift, −0.18cm remainder
(using most recently reported alignment, interpolated raw LIO base-center pose).
At CP0001 (552.31s) the corresponding values are 10.46, 0.67, 9.73, 0.02, 0.05cm.
C2's nonfixed mean Z error +10.59cm is consistent with 8x +10.15cm.
The vertical difference is established before/during outage entry, not created
by recovery ramp at its end. This does not establish that rejected fixes were
true or that accepting them is desirable; baseline may obtain a favorable offset.

Stadtgarten Seq1 (1x): after the second outage ends at 452.8s, C1 rejects
348 consecutive eligible fixes at 453.1–487.8s. Checkpoint 4001 at 481.30s:
C0/C1/C2 3D errors 0.044/1.456/0.044m. This explains most of C1 fixed-phase
regression. After the ninth gap, C2 bridge rejects 115 fixes at 1403.5–1414.9s;
no accepted factor in that raw-Fixed island. TS009 (732.06s) C0/C1/C2 errors
0.087/0.084/0.419m, during C2's recovery confirmation delay. Most recoveries
first submit at 1.1s vs C0 0.2s. These observations are not a truth label for
individual GNSS measurements or a justification for weakening the gate.

## Phase B (only Construction Seq2, 1x)
Same pinned HF, Super-LIO, raw bag, extrinsics, gravity, initialization,
GNSS model and alignment walk. All variants run from cold start.
- D0: C0 (legacy raw eligible clock, quality off).
- D1: C2 unchanged (legacy trusted clock, recovery gate).
- D2: C2 recovery gate/weights, Hold driven by independent raw eligible clock.
- D3: C0 GNSS model, diagnostic Hold tape from Run10 C2 anchor_events.csv,
  exact sensor-time half-open intervals; source hash in run11_hold_tape.yaml.
  This is a diagnostic intervention only, not an online production policy.
- D4 (ramp only) deferred: observed bias begins before recovery, not after it.
No upstream patches or production config changed. New parameters opt-in,
legacy is default. Log raw Fixed, eligible, legacy reliable, submitted, quality
trusted and actual Hold choice for every LIO submission after lock;
actual buffered factor status from HF factor_events.csv separately.

Integrity gate: all 4 cases complete, matching LIO SHA, same 16 checkpoints
and phase identities, >98% expected scans, >=99% baseline output duration,
D2 clock matches raw eligibility, D3 decisions match tape. Record per-point
error, all/phase RMSE, Z mean and centered standard deviation, Hold transitions,
GNSS accepted/buffered, per-gap correction and recovery delays, local/global
steps. Report old accuracy gates for interpretation; do NOT promote D2/D3.
Estimate contrasts and interaction on mean nonfixed Z as diagnostic only:
D2−D0 (GNSS gate effect under raw clock), D3−D0 (tape Hold effect under baseline
GNSS), D1−D2−D3+D0 (interaction / differing endogenous vs taped schedules).
One added repeat of C0/C2 complements existing Run10 1x results; verify
reproducibility before conclusions. D3 not a deployable algorithm.

## Phase C/D conditional
After reviewing B, revise recovery/hold logic only where causal evidence supports.
Do not accept bad fixes simply to match the control's vertical offset.
Repeat 1x C0/C1/C2 and candidate in both sequences as necessary, then original
Run10 predeclared gates for candidate. Only after both pass, regress on not-yet-used
Construction Seq1 and Stadtgarten Seq2, no GT in online logic, no default tuning.
