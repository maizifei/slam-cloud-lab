# E1-R — strict association integrity repeat

Original E1 (49515315198) reached all 87 checkpoints in all six variants,
but SG1 R0/R4/R5 had one association rejection each. Original artifact
16894866129 and summary 16894711458 SHA-256 verified.
- R0 LioAbsolute @1762267938.080237627: 25.8651 ms.
- R4 GNSS_fixed @1762267980.500000000: 27.8966 ms.
- R5 GNSS_fixed @1762267960.900000095: 25.4977 ms.
HF limit 25 ms. GNSS pairs were valid and attempted submission, but no
buffered factor resulted. The rejects occurred at distinct stamps;
likely immediate submission before the next state key is available,
not established deterministic timing failure. No threshold relaxation,
timestamp shift, new factor delay, change of playback rate or tuning.
All six had identical front-end LIO at 15781 timestamps and all 36
checkpoints. R0/R4/R5 original results are provisional.

Repeat only SG1 failed variants at 1x using original native 10 Hz code.
Verify original raw manifest, conversion and metadata and exact converted
DB3/metadata hashes. Reuse only valid V0/R2/R3 and three valid sequences
from E1. Preserve original failed artifacts and any new first failed
attempt. At most two fresh attempts per failed variant: use first
integrity-valid attempt, never select by accuracy. If strict gate remains
unmet, retain failure and separately diagnose causal state-key scheduling
(e.g. existing 30 ms factor-delay diagnostic) rather than weaken the gate
or silently mix algorithm configurations.

V0 87-point RMSE 0.2793 m, XY 0.2259 m, Z 0.1642 m; R5 provisional
0.6479/0.6087/0.2221 m. Keep V0 historical candidate. R4/R5 are not a
universal replacement. Subsequent controlled offline tests should isolate
quality gate and reference alignment parameter effects separately.
