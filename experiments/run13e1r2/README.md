# E1-R2 — same-file SG1 repeat and logical fingerprints
E1-R run 49577011105 failed before replay: raw source and conversion audit
files all matched, but regenerated DB3 SHA-256 differed. The old DB3 has
not been retained, so cannot prove logical equivalence or attribute byte
differences to SQLite internals. Do not reuse old SG1 variants.
Keep original raw digest, native 10 Hz config, 25 ms association gate,
and 1x replay. Re-run all six on one freshly converted file, record
canonical fingerprint over topic schema and each timestamp/name/payload
in recorded order, plus byte SHA-256 before and after the six replays.
Retain every failed attempt, choose first integrity-valid repeat only,
at most one repeat per variant and three extra total. No accuracy-based
selection. Merge original three independently passed sequences only.
If association rejection persists, independently validate causal scheduling
rather than weakening the gate. E1-R2 must not claim compatibility with
the prior regenerated DB3 on byte or logical level.
