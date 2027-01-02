# Map-5 AM/AN/AO/AP (2027-01-02)

AK run 53260694248: 15/16 replay jobs passed; six AL jobs failed due to
missing json import after write. Five completed metrics survived. Transition01
raw has 648 adapter submissions, 573 buffered and 75 unexplained (37 s identical
reported position; horizontal sigma 17.88 to 49.48 m). The exact ledger gate
is not relaxed. AM recomputes every score using verified archived input trees;
Transition01 filtered is eligible even though raw remains excluded.
MAG4D raw is not a GNSS fusion pass (zero factors), and G-wide is a failed
accuracy diagnostic. No production promotion or HF core change.

AN uses previously locked *different named traversal* geometry (campus04,
circle10), new native query tapes (campus09, circle02), and exact archived
reference only for bounded initial seed and posthoc assessment. Use only
past match feedback after initial seed. Separate session names do not certify
independence; reference pose-frame and genuine real-time receipt remain open.
No map factors emitted in this qualification round.

AO checks source-only 30 s yaw/translation windows and next 60 s holdout
consistency, source covariance, repeated positions, and exact graph ledger.
This does not certify clocks, lever arms, reference or hardware heading.

AP single fixed experimental horizontal minimum sigma change 0.03 -> 1.5 m,
vertical unchanged (0.06 m). Compare exact raw sensor histories and unchanged
frozen runtime on three independent FPV2 sequences. This is a predeclared
stress/ablation control, not covariance calibration or recommended parameter.
Do not widen MAG4D initialization or repeatedly tune Transition00.
