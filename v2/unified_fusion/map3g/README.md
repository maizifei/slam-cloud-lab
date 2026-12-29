# Map-3-G closure and Map-4-A independent map/source intake

## Map-3-F (run 52635278552)
9 successful, 1 failed, 1 skipped. All native replays completed.
- Balanced-52 + Watchdog: 467/562 attempts, 452 actual map factors, 437 in
  the 461.4 s FIX gap, sparse XYZ RMSE 0.129728 m, same-map trajectory
  difference RMS 2.202 mm, maximum map-factor interval 16.314 s.
- Historical-light + Watchdog: 467/562 attempts, 444 factors, 437 in gap,
  0.129861 m sparse XYZ RMSE, same-map difference RMS 2.109 mm, max
  factor interval 42.576 s. Original all-scan >=80% published coverage
  screen failed; scheduled attempt denominator is distinct.
- Balanced-26 + Watchdog: actual native graph audit passed (5864 LIO,
  1117 GNSS, 438 MapAbsolute, 430 in gap); original all-scan coverage
  screen failed. Extra cross-run mixed matrix element tolerance <1e-5
  failed at line 49; independent score was skipped. Do NOT report RMSE.
  Original measurement, source epoch and input fingerprint exact.
  Cross-run T_map_world translation difference 0.013352 mm and
  orientation difference 0.000541869 deg arise from independently captured
  local HF startup state. Both bindings satisfy W*C=M; derived relative
  relation residual 4.44e-16. Original failure retained.
- Normal-priority-26 always-on: 543 map factors (435 in gap) vs 468 (430),
  longest map gap 17.334 vs 25.478 s. Sparse XYZ RMSE 0.132605 vs 0.130467 m:
  better match availability, not better accuracy. Source-only geometry
  reproduction passed. No upgrade.
- Translation-only F3: on 25% failure sample max recovery step 1.2961 m
  raw -> 0.0972 m fast / 0.0870 m slow; fast catches up at +5s, slow lag
  0.233 m. Stable full-map control zero triggers/exact unchanged output.
  Orientation is raw HF, not corrected. Source-time diagnostic only.

## Next jobs (parallel, no main/R4/frozen 17-sequence changes)
G1: integrity-only re-audit the existing F1 balanced-26 artifact; reconstruct
exact original CDR and retained geometry; native run files unchanged; no
new 599 s replay. Exact measure/source/fingerprint and each native binding
are strict. Replace the inappropriate cross-run elementwise mixed-unit
comparison with explicit local-capture relation and physical repeatability
screen (1 mm / 0.01 degree). Record both old and new results, no reset or
query-fit. Original all-scan coverage failure remains. Independent scoring
G1-S is conditional on complete integrity re-audit.
G2/G3: Normal-priority-26 + identical Watchdog, same-map F4/F5 control,
native + score. Compare published/attempted and original all-scan screen
separately; retain graph counts, gap durations and sparse control scores.
G4: reproduce actual F52 and F26 scheduler trace decisions, with only numerical
arithmetic tolerance 1e-8 in offline stress test. Simulate constant 5m east
offset, 3m step, 0.1m/s drift, invalid covariance, missing fixes. This is
synthetic fault observability, not GNSS factor rejection or natural fault
detection efficacy. Local result: step detected transiently; persistent
offset/slow drift not reliably identified, invalid and missing trigger
attempts. Do not make the motion chord a sole GNSS correctness gate.

Map-4-A1 D03/D04: independently lock partner prior-map benchmark archives
(ref db89a46e13475f06c80e1cf2ce5331aaa761455e), full map geometry and original
catalog, causal native S3 LIO evidence. Verify source-time AND native receive
causality and strict high-rate timestamps; record gaps and missing epochs,
not claim pose truth. Compare 26% and 52% balanced/normal-priority exact-point
subsets on both maps, using only map coordinates and original K12 normal
quality; same 1m quotas at each budget, no query cloud/pose selection.
D03 independent mapping session EIL_Mix / EIL_Box; D04 official outdoor_hard
map / 01a+b. No query reference or seed pose read, no graph replay.
Native adapter not actioned yet: empty child frame, nominal extrinsic,
raw IMU scale semantics, missing deskewed cloud stream, fixed map binding,
natural D04 IMU gaps, GNSS not in qualified catalogs. D03/D04 remain
diagnostic_only; verify absolute frame/extrinsics/reference independence and
then run map-only HF with GNSS entirely disabled, before combined GNSS.
Partner branch is read-only; no other research branch modifications.

Five jobs independent; two evaluators depend only on their own upstream audit
or native replay. Candidate promotion remains false. Avoid further single
Construction sequence hyperparameter sweeps before cross-dataset validation.
