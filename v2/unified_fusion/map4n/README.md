# Map-4N — D07 map-density retry and byte-exact feedback ablation

Parent Map-4M `6764291e1cf41fc094fb1a623892ea81705d1fd4`, run 52902348465.
All changes additive. Frozen HF core/adapter signed runtime, map guard, graph
association 25 ms, producer age/deadline 400 ms, innovation and coverage screens,
R4 and existing 17-sequence baseline remain unchanged. Diagnostic only.

## Map-4M actual closeout
Four actual jobs succeeded (historical Map-4L closeout, full H repeat,
full live M, full H/M pair). Map-density job failed immediately with
`TypeError: main() missing 1 required positional argument: 'out'`; original
invocation omitted the baseline directory so no PLY or density comparison ran.
Dependent density jobs were skipped. Lock the original failed evidence. Retry
with explicit named parameters, preflight and stderr+stdout retention; reuse
the unmodified Map-4M density implementation.

Independently rerun the archived H/M audit locally on digest-verified artifacts.
The report matches CI exactly; see local-full-pair.json and local-M-report.json.
Full H and M: identical 164451 IMU, 8214 LIO CDR/receipt rows, 8212 actual LIO
factors with the exact same source epoch set, zero strict association rejects,
same frozen binaries, GNSS absent. M: 273/273 produced map factors actually
buffered, 8095 optimization updates / 8093 optimized states, HF span 821.20 s,
output gap <= 50.883 ms, maximum map association 10.549 ms. Map innovation p95
0.088485 m; max 0.146748 m. 727 attempted, 454 geometry rejects (389 support,
56 split reject, 7 rank, 2 nonconvergence), no producer deadline misses.
273/727 (37.55%) graph coverage still below 75% screen; edge-inclusive maximum
outage 52.00 s, tail outage 0.43 s. 405 causal HF and 322 acknowledged-map seeds
independently reconstructed.

Map-4L warmup M (192 factors, 26.41%, 159.33 s max outage) vs Map-4M full
(273, 37.55%, 52.00 s) is a promising comparison, but changed startup input and
separate run scheduling; do not infer a sole causal effect. Full input now
passes strict startup in repeat H and M; no further arbitrary LIO prefix
removal. Reference-free relative H/M trajectory difference 0.423 m RMS /
0.806 m max after anchor is not a truth accuracy metric.

## 13 actual jobs; independent initial work
* Closeout: independently verify actual H/M logs and prior full pair; preserve
  original Map-4M density failure artifact, prior Map-4L warmup strict failures.
* Density retry: retrieve only source PLY, verify exact v10 PCD hash, same map
  origin and 0.05 m / raw variants (no query reference).
  On completion, run two isolated oracle jobs with same fixed 84 epochs and
  nominal frame hypotheses; four causal-seed shadow jobs (v05/raw x warmup/full
  actual M seed histories; same exact 727 qualified body scans); no new graph
  admission. The density summary requires both causal histories and both oracle
  hypotheses improve, retain >=90% original admitted observations and all
  retained pose comparisons <=0.3 m / 5 deg. Only then choose candidate for
  subsequent diagnostic replay; not a promotion.
* Shared M tape: reuse archived full IMU/LIO raw CDR. Build exact original
  source scan/anchor roster once, verify against Map-4M full arm, serialize
  anchor/scan CDR once, persist actual SQLite and all member hashes. Compare
  historical CDR per topic honestly, no assumption of old reserialization
  equality. Two full-rate 1x M arms fork identical complete bag (not rebuild)
  and only change feedback mode: ack-then-hf repeat and hf-always (causal
  ack/fixed fallback still possible). Same original v10 map, source-time
  gate, frozen backend, anchor and covariance. Compare both against exact
  shared full H control and old M, separately report strict gate, actual
  admitted epochs, acceptance-set overlap, outages, seed provenance,
  wall/producer timing and relative trajectory differences. Repeat separates
  runner variability from policy effects. No oracle used in live runtime.

Limits unchanged: privileged one-time reference-derived initial seed chosen
after exploration, nominal IMU g-to-SI and physical pose frame/CRS/extrinsics
and map covariance not certified; no independent global initialization or
formal GNSS/map accuracy result. No main/default baseline promotion.
