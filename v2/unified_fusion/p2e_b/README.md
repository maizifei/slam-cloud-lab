# P2-E-B1 — frozen R3 candidate systematic regression

R3-R1 run 52085435849, 4/4 jobs. See `../P2_E_A_R3_R1_RESULTS.json` for exact receipts.
Campus07 causal gate/hold decisions and RMSE repeatability passed on three full native runs; snapshot-selection epochs still differ. Candidate binary, not default deployment.
One candidate archive 17965977687; verify digest, provenance, all inner checksums, runtime receipts before/after, no build or algorithm edit.

## E-B1 scope: 13 unique 1x full-sequence replays plus aggregate
- RTK-SLAM: all four, including Construction01 sentinel, Construction02 and both Stadtgarten heldout sequences. Terminal empty scan allowance only for the locked 573 terminal frames of Stadtgarten02 (no interior tolerance).
- MSN-DE: Campus06 native CustomMsg sentinel; Campus07 causal 3 repeats already validated under this exact binary. OpenSky01/02 and Campus03 PointCloud2 need separate historical acquisition/decoder routes; deferred to E-B2, not counted as passed.
- i2Nav: all eight (five newly covered and three sentinels). Retain existing OEM7 zero-delay stride5 QR/no-Hold profile and covariance default legacy_latest. The causal policy is an explicit native 10/1 Hz experiment only: i2Nav causal policy qualification is a separate follow-up, not claimed here.
- Native: covariance policy causal_report_history, original 80 ms factor delay, strict 25 ms actual buffered association, raw/callback receipt equality and no map input. No quality threshold change.
- Report historical 6-metric symmetric parity with exact counts, preserve LIO symmetric parity as input/front-end control and test HF one-sided non-regression using the same historical tolerance; never relabel historical parity failures as passes. Report LIO versus HF independently, motion-compensated peaks and covariance trace checks. Historical RTK SQLite can differ physically: retain exact raw source, reference, metadata, historical header tapes and immutable new canonical CDR; cross-run full serialized payload identity not proven if physical hashes differ.
- i2Nav source and conversion manifests remain exact; strict factor and startup audit required. Two historical association exceptions are not waived.
- E-B1 is evaluation, not admission. Missing or blocked cases remain failures in aggregate. No estimator/default/main edits. E-B2 (remaining three historical MSN routes), combined 17-sequence report and focused investigation of any new failures before decisions about P3/Map-1.

## E-B2 — three MSN-DE heldout routes in parallel
Same archive and explicit native causal policy. Reuse C3-B4-B OpenSky01/02 data-only decoder checkout and locked five archive volumes; preserve required decoder configuration in that isolated workspace. Campus03 uses registered PointCloud2 input and receipt deserializer. The actual algorithm checkout, executable and HF shared objects remain common. Restore prior compact evidence-derived parameters (apart from explicit unified rate/profile and covariance policy), exact normalized DB and metadata/calibration, exact callback stamps, matching paired reference hashes. B2 emits its own three-case report; combine both batches and Campus07 R3-R1 evidence after completion. No additional build.
