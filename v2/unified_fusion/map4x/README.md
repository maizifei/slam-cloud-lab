# Map-4X — R2 closeout, causal map observation supply and conflict diagnosis

## R2 acceptance (run 53080709340, a98d1db)
11/11 jobs passed. Recorded full-sequence 1x HF replay (17440 output samples, ~875s) with 175191 IMU, 8628 LIO and 3540 fixed GNSS input messages. All arms 8624 actual LIO factors and one pending LIO at shutdown; no claim of zero terminal pending. G-anchor/J-sparse/J-dense share exact 2810 GNSS submit source epochs (722 pre-approval, 8 recovery wait), matching CDR and core; M/J dense share actual 152/152 buffered map factors incl. 34/34 during 192s longest fixed gap. M/J sparse 17/17, none in gap. No map factor in G-anchor. Signed dataset adapter only, not a generic release. Sparse M old/new exact input, 16726 common output epochs of 17440/17440 samples, max position delta 0.00887m, max rotation delta 0.001287rad; method-level numerical regression, not byte-exact trajectory playback.

Official 18 post-anchor diagnostic controls (5 within gap, 6 afterwards), source survey holdout gate only; no query fitted transform.

| arm | XYZ RMSE m | gap m | after gap m | max step first 5s after gap m |
|---|---:|---:|---:|---:|
| LIO | 1.847592 | 1.701933 | 2.638662 | n/a |
| G-native | .776125 | 1.195799 | .781323 | n/a |
| G-anchor | .482986 | .674379 | .561821 | .630653 |
| M-sparse historical | 1.554465 | 1.036190 | 2.513032 | .073003 |
| J-sparse | .482370 | .672786 | .561821 | see artifact |
| M-dense | .094226 | .120533 | .079059 | .072993 |
| J-dense | .268137 | .203153 | .419492 | .073948 |

Max output interval 54.876ms G/M/J. M-dense better than J-dense on this sequence; do not claim GNSS generally harmful. R2 input map observations are causal recorded geometry-shadow results, not live matcher/HF scheduling. Source map survey holdout gate (not query trajectory) and GNSS covariance unqualified; no formal accuracy or production promotion.

## Parallel plan
- Three independent full-frame real J replays, same signed W binary, same core, exact original IMU/LIO/GNSS/anchor bytes and delivery timestamps. Intentionally thin only recorded map CDR rows from R2 dense input. Outage = causal fixed delivery age >=2s or 5s recovery hold after a >=2s fix-delivery gap; periodic20 = minimum 20s between offered recorded map observations; hybrid20 = periodic20 OR outage/recovery. Local lock+selection preflight 95/33/105 total, 33/8/33 within longest gap. These policy values are predeclared diagnostics, not optimized thresholds. No future GNSS or query truth for selection; longest gap only retrospective scoring. Full geometry feedback still generated all original measurements, so this is map observation supply ablation, not physical light-map construction nor compute saving. Record every decision.
- Each replay independently scores using R2 exact G-anchor/M-dense and common official query control roster (strict equality), and compares to locked R2 J-dense; actual graph factors and GNSS epochs independently verified. Archived R2 geometry and runtime are reused without rebuild.
- Signed R2 residual diagnosis: per common actual GNSS/map epoch, compare innovation norm and direction in common ENU, stratify before/inside/after gap; do not equate innovation with independent truth error or calibrated NIS. Local result map position innovation RMS M/J = .08850/.23939m, gap .09111/.23008, after gap .06187/.38076; J larger at 97.1% of gap and 95.5% post-gap map epochs. This motivates isolated future covariance sweep, not automatic retuning.
- Independent frozen feedback geometry compute profile on same 203 scan roster, check prior decisions/seed epochs and pose differences against W run. Report P50/P95/P99/max and counts <=200/500ms, CPU and wall. Excludes map startup, ROS transport, online queue and HF integration; not end-to-end real time.
- No modifications to HF core, Super-LIO, original joint adapter, covariance or matching thresholds, no promotion. Follow-on: conditional GNSS trust experiment in a separately signed diagnostic adapter only after review; end-to-end online matcher and cross-dataset qualification remain outstanding.
