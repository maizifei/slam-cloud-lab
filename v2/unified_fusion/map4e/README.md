# Map-4 B1 / A6 / A7 / H2
Run 52704060621: all 8 completed jobs successful, ZIP digests and extracted
trees independently verified. ROUND_REVIEW.json records each actual result
and new local real-archive preflight.

## A4/A5/H1 disposition
D03 full map oracle 0/99 despite 97.86% median near support, median planar
support only 25.64%; N26 oracle 62/99. D03 N26 causal 36/100 vs 30/100,
longest outage unchanged 53.95s. D04 full oracle 133/418 qualified
(259/677 unscored, not extrapolated); median fixed/nominal-reference near
9.14%/96.59%, median fixed pose discrepancy 23.21m/8.13deg. After 60s
median discrepancy 24.25m. Full & N52 A5 both 103/677 vs 51/677, no lost
old accepts, edge-inclusive tail still 576.60s. This is a LIO initial
pose/coverage and geometry problem, NOT a mandate to relax matcher gates.
H1 confirms H0 graph mechanism and numerical finite-state checks only.

## Independent next jobs
B1-build: pin native Super-LIO c13c5de2 and exact Livox message source, apply
single blob-checked diagnostic-only C++ patch at kf_init and Output; verify
patch hash/unchanged config, compile once. Two B1 real replay jobs depend
on that single build and run in parallel. Re-acquire exact old full source
tapes, verify source manifest, no map/seed/reference/GNSS at runtime.
Directly archive native dense body XYZ, actual world XYZ and full raw
world-from-IMU rotation matrix/translation at first native output per
source second. All native outputs include filtered start/end, actual state
epoch, consumed IMU bounds/count, uncompensated tail & before-first
counts, velocity and biases. Initialization record includes exact native
mean raw IMU and scale. Verify direct body->native-world reconstruction,
source exact point/epoch association and byte-identical matching independent
published world capture where uniquely paired. Keep unresolved and ambiguous
epochs, do not restamp, renormalize native R or silently substitute body data.
Instrumented binary NOT frozen baseline; numerical equivalence of separate
replay is not asserted. Source patch verified locally against exact blob;
actual native compile/replay to be established by CI.

A6 (3 independent): D03 N26 / D04 full,N52. Independently score A5 accepted
and newly accepted observations against nominal reference, same 150ms bracket,
no extrapolation/fit. Record unscored counts, residual and scaled information
conditioning (not covariance calibration). Local actual results:
- D03 N26: 36/36 scored, nominal position RMS 4.24cm; new 6 RMS 5.32cm.
- D04 full: 66/103 scored, nominal position RMS 10.13cm; new 33/52 RMS 11.01cm.
- D04 N52: 66/103 scored, nominal position RMS 9.82cm; new 33/52 RMS 10.71cm.
These are conditional diagnostic discrepancies, not formal accuracy.

A7 (2 independent): D03 N26 / D04 full. Use past H0-only trajectory witness
plus native high-rate LIO epoch bridge to predict current pose relative to
last earlier accepted map observation. 50ms state-domain lookback, max
150ms HF age, 15ms high-rate bridge age; fixed 250ms prior accepted result
delay. No real callback timing claim, no map->HF feedback, no reference
access, no covariance changes and no relaxed matcher gates. If unavailable,
fall back to causal LIO. Compare against A5 on exact roster. Local D03
20/100 vs A5 36/100, only 11 common, 25 old lost, 9 new, outage 33.00s vs
53.95s. Negative availability/pose agreement tradeoff, do not promote.

H2 (2 independent): D03/D04, exact raw IMU epochs and original H0 LIO/HF
trajectory. One common nominal reference anchor; compare relative motion
and source-domain gap windows, no trajectory fit. Local D04 first gap
1.75s after: LIO-to-nominal relative discrepancy 0.83m/10.59deg,
HF 2.32m/21.00deg; at 30.75s 7.68m vs 10.24m, respectively. Second gap
1.72s after: 0.064m vs 0.086m. First gap plausibly responsible for major
degradation; association not causation proof. No qualified 2s stationary
reference window under 5cm/2deg and <=150ms reference bracket gate in either
dataset. Raw first-second mean norm D03 1.0092, D04 0.9925 supports g
hypothesis only; axes/scale/initialization remain NOT physically certified.
H2 evaluates reference only outside HF and native replay.

A6/A7/H2 and B1-build start concurrently; B1 native D03/D04 execute in
parallel after shared compile. No formal map admission or actual M replay
until body/frame/time/covariance contracts reviewed; eventual H/M exact-tape
paired HF replay can support sparse validated map factors even if long
coverage gap remains, provided unavailable observations stay absent.
Freeze R4, 17-sequence baseline, main, partner and GLoc.
