# Dataset Infrastructure rollout — DS-0 / DS-1

Base: 2d4100b3383decf802b994a4c5e7d66e152797d5 (main). Independent development branch feature/dataset-infrastructure. No estimator, historical catalog, request, bundle key or benchmark baseline changes.

## DS-0 audit
- Branch audit: 29 heads enumerated; 9 primary branches recursively inventoried (including evidence/v2); selected sources read.
- Core five: 72 sequence identities (4 RTK, 17 MSN, 10 i2Nav, 27 FPV2, 14 MAG4D). Maps/GLoc discovery adds 11 JEPLO/Koide/TIERS entries; combined 83. This is an audited inventory, not a count of verified full downloads.
- C3-B4-D: 17/17 reproduced metrics and coverage; 15/17 strict association. Keep Building00/Street02 diagnostic exceptions. Six existing v2 bundle recipes separate from 17 historical results.
- FPV2: 27 source metadata, eight LIO diagnostic, one recorded-LIO fusion candidate; no generic admission. MAG4D: 14 inventory, three LIO diagnostic, two branch-local fusion executions; no generic admission.
- D03/D04 map and GLoc source locks indexed; TIERS README-only. Further inspection of newest track-specific receipts, D07, remaining data candidates and historical branches is pending.

## DS-1
Single discovery registry with sequence aliases, explicit evidence status and immutable provenance; generated catalog and query-only CLI. Local validator and parallel CI verify schema invariants, catalog reproducibility and evidence commits. Historical V1/V2 execution registries remain untouched.

## Parallel next steps (after this CI)
| Work | Scope | Gate |
|---|---|---|
| DS-2A | Wrap existing v2/data providers: HF, Kaggle, OneDrive; review scoped Google Drive plugin and Zenodo public provider. | Metadata/cold/fail-closed tests, exact hashes, no secret output |
| DS-2B | Reuse v2/data normalizers and bundle; add versioned adapters separately, not modify old contract key. | Fixture normalization/physical contract and bundle parity |
| DS-2C | Complete sequence-specific provenance for C3, latest map/GLoc and MAG4D/FPV2 branches. | No optimistic promotion; document data-vs-benchmark gaps |
| DS-3 | Implement common prepare/validate/resolve execution routing separately from discovery; use existing immutable recipes. | Deny unqualified routes; functional tests |
| DS-4 | Parallel source and short replay qualification on available data; then frozen non-regression. | No heavy runs until reviewed requests |
| DS-5 | Gradual consumer migration, README entry on main after explicit review. | Historical runtime contracts intact |

No main merge in DS-0/DS-1. This phase consumes no raw cloud datasets or OAuth secrets.

## DS-2A/B/C initial tranche
- DS-0/DS-1 commit 694d86a77518f213373680197b93d7cf1c18899b: Actions run 52715315127, 7/7 jobs success.
- DS-2A: wrapper source metadata preflight across core five: no downloads, no changes to historical locks, separate read-only probes. GDrive verifies publisher size and MD5 where locked; SHA256 only when provider returns it. Missing/changed MD5 fails. MAG4D inventory-only rows have size checks only.
- DS-2B: route plan for all six legacy bundle routes via unchanged v2/data/cli.py; alias dedup, unsupported recover and candidate admission rejected; frozen bundle corruption fixtures remain existing tests.
- DS-2C partial: add MAG4D inventory and three immutable source/reference lock references; other latest map/GLoc receipts still pending. No generic execution authorized.
- DS-2 gate: parallel source jobs and route/bundle gate. Actual cold/recover data-plane validation remains DS-4; do not misinterpret metadata checks as payload qualification.

## DS-2 closeout and DS-3-A / DS-4-A launch
- DS-2 source/route run 52715777493: 6/6 jobs; DS-1 regression run 52715777531: 7/7 jobs. Five metadata gates passed; no raw payload or accuracy qualification. Six legacy plans resolved; planning alone still denies execution.
- DS-3-A: explicit reviewed request for one sequence per legacy provider, two cold and one recover; gate requires exact canonical request translation. Calls existing data-only reusable workflow unchanged. Final audit requires manifest, comparison, exact locked topic counts, reference isolation and matching contract key. No algorithm build or promotion.
- DS-2C supplemental provenance: D03/D04 G5 evaluator-only diagnostic; D07 R4 full download but registration not ready; GLoc JEPLO M0 nominal mount is not G1/U0. No promotion, routes unchanged.
- DS-4-A is the actual data-only matrix. Do not infer execution success until all jobs and aggregate receipt pass. FPV2/MAG4D standalone data recipes and separate map/query/reference bundle contracts remain future work.

## DS-4 next tranche
- DS-4-A: RTK and MSN verified, i2Nav conversion passed counts but failed contract hash; final aggregate skipped. DS-1 regression 7/7 passed. See [DS4.md](DS4.md).
- DS-4-A-R1: independent one-ULP contract reconciliation with strict frozen bag and truth checks, preserve logs; reuse prior successful receipts without heavy reruns.
- DS-4-B1/B2: parallel pinned FPV2/MAG4D candidate full data preparation. DS-4-C: isolated map/query/reference manifest, fixture validation and D07 map/reference subset check. DS-5-A: consumer projection only, no benchmark migration or promotion.

## DS-4-D / DS-5-A/B tranche
- DS-4-A-R1/B1/B2/C run 52759938260: 5/5 successful. Seven ZIPs and selected compact JSON verified/persisted; i2Nav this time exact contract bag/truth parity, no actual float adjustment. Five representative preparation receipts (three legacy, two candidate) not generic admission. [DS5.md](DS5.md).
- DS-4-E / DS-5-A: remaining three legacy data recipes in parallel with real native CAS handoff; four parallel diagnostic map/GLoc asset handoffs using locked previous geometry/reference ZIPs. No estimator build, no accuracy promotion.
- DS-5-B: lightweight frozen diff and existing contract tests. Full algorithm/non-regression replay and main merge remain pending review.


## DS-5 closeout / DS-6 independent tasks
- DS4-E/DS5-A/B Actions run 52772813671: 10/10 jobs passed. All six immutable legacy bundle recipes have verified full data preparation; the latest three additionally have actual runner-local cold publish, warm restore, and unprivileged sensor/calibration-only readback. Four sampled asset handoffs contain 104 query geometries; no registration accuracy or verified independent reference.
- Persist nine verified artifact ZIP identities and 27 JSON members in `datasets/preparation/DS5`. Unified `preparation verify-all/list/resolve` handles eight representative prepared sequences; `verify` retains its DS4 historical behavior.
- DS6-A: explicit frozen native full fusion replay of RTK construction_seq2 and MSN campus07 (reviewed native timing/profile only); source and runtime gates must pass before reporting metrics. DS6-B: independent evidence verification and frozen fence. DS6-C: four parallel geometry-consuming jobs. DS6-D: independent FPV2 GNSS candidate quality and two MAG4D candidate GNSS bundles. No automatic promotion, generic executor or main merge. See [DS6.md](DS6.md).



## DS-6 outcome / DS-7 independent tasks
- DS6: 11/12 Actions jobs passed. RTK construction_seq2 and MSN campus07 native replay and strict callbacks/association passed; RTK is sparse checkpoints and MSN is conditional ENU antenna reference (not independent ground truth). RTK regenerated DB differs bytewise, but frozen metadata/header and semantic checks passed. MAG4D two candidate GNSS bundles verified, four geometry-only consumers verified; FPV2 source/quality complete but timestamp coverage gate failed, no promotion.
- Archive eleven compact Artifact ZIP identities (37 members) and verify them offline with `python -m datasets.preparation_ds6 verify`. No raw sensor or truth payload committed.
- DS7: explicit new native compatibility cases (not frozen historical parity), isolated FPV2 coverage repair/retry, unified reviewed benchmark plan, independent archive and baseline regression. i2Nav historical recovery blocked by conversion receipt mismatch and unavailable expired artifact; retain strict B2 gate rather than permit an unreviewed route. Do not merge main or change original baseline.



## DS-7 closeout / DS-8 request-selected execution
- DS7 four workflows: 8/8 jobs passed. Three additional RTK/MSN native compatibility replays passed actual source/consumer/callback/association/evaluator gates. FPV2 R1 exact timestamp endpoints and transport payload byte parity passed fresh cold decode; GNSS-only candidate, not full fusion admission.
- Archive seven compact ZIP hashes and 46 members under preparation/DS7; combined verifier reports five verified native replay routes and four verified geometry consumers. Historical DS6 failure stays archived.
- DS8 explicit committed request creates separate native and geometry matrices, per-job rechecks before heavy work, original adapters and evaluation scopes, no generic execution. First smoke selects MSN campus06 and D07 / Koide indoor only. Onboarding template records source, sensor/reference semantics, roles, physical qualification, acceptance and evidence.
- Independent i2Nav Building00 cold compatibility is a new reviewed scope, not historical B2 recovery. Original DS4 compact conversion is byte locked; compare fresh metadata except measured elapsed_s, exact DS4 source and five B2 core payload hashes. Full original runtime/evaluator gates required. Historical B2 conversion unavailable, no historical full byte parity or promotion. [DS8.md](DS8.md).



## DS8 closeout / DS9 final adapter validation
- DS8 9/9 jobs passed: MSN campus06 request-selected runtime_extension, D07 and Koide indoor exact compact geometry parity, i2Nav Building00 new cold compatibility full 1x with all 15 gates. The old historical B2 full payload remains unavailable; new qualification is separately scoped.
- Seven plus one compact artifacts (eight total), 43 selected evidence members archived, DS8 verification returns six native/compatibility routes and four geometry consumers. i2Nav monitor counts are not B1 exact callback traces. Its reference is evaluation-only local ENU alignment.
- DS9 request selects RTK construction_seq2 via original runtime_native and i2Nav building00 via i2nav_compat. The geometry matrix is empty and must skip execution. Separate lightweight status/registration/onboarding and frozen regression jobs; no candidate promotion or main merge. [DS9.md](DS9.md).

