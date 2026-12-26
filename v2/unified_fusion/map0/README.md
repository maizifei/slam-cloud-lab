# V2 Unified Map-0 – prepare while P2 runs

Architecture and roadmap: [approved direction](../MAP_FUSION_ARCHITECTURE_REVIEW_20261226.md). This is a preparation track, no estimator, HF, profile, default or executable catalog changes. Map-1 starts on a frozen P2-E version. P3 GNSS paired benchmarking remains the primary precision track.

## Parallel jobs

- **A – Construction 01 -> 02**: verify archive identity and every file of the historical maps, sensor tape, and actual query packets. Recover all 587 scan packets (21 startup, 566 tracking), bind source epochs exactly to archived LIO, verify full/light exact point subsets, verify 547 frozen diagnostic map observations against packet hashes and the two separate coordinate certificates. Recompute historical control errors from raw G/F/S and the same-source L/H outputs. Output a seed-free scan index and evaluator-only receipt. The complete historical packet tape is suitable for a future *recorded* Map-2 fixture; current Unified native scan/pose identity still requires proof.
- **B – Stadtgarten 01 -> 02**: independently lock official references by revision and bytes and calculate physical nearest control spacing. Do not equate reused IDs or surveying positions with point cloud overlap. Qualify the next map pair only after full cloud/trajectory overlap, registration, and query independence checks.
- **C – Mag4D**: use the same pinned read-only gdrive provider and explicit five-file map/reference lock on Library/Circle; verify size, MD5, SHA256 and PLY headers. The PLY/pose pair has the same sequence name; it does not prove independent prior mapping or independent truth. No ENU qualification or precision claim, no raw cloud or personal Drive listing persisted.

The historical asset workflow uploads compact receipts only. Existing artifacts are locked by numeric ID, SHA256 and archive size; all controls are fetched in the evaluator-only directory from the pinned public release. Historical clouds and reference data must later be separated from the estimator. The available artifacts have finite retention; before expiry, preserve verified source recipe + immutable fixture in the project CAS or recreate against original locked sources. No dependency on the Library copy.

## Benchmark contract

See [machine-readable contract](benchmark-contract.json) and [source locks](assets-lock.json). All arm labels are explicit. Historical receipts carry no promotion. Map/GNSS optional capabilities are planned, not currently enabled in the Unified estimator. For future M-only and all-off runs require no GNSS subscription/callback/factors when GNSS disabled and no map endpoints/factors when disabled.

## Stage exits

1. Map-0: independently pass the Construction asset gate; report secondary candidate receipts separately. Mag4D, Stadtgarten and other data do not block preparation of Construction.
2. Map-1: after P2-E, expose independent optional inputs and fixed W, M and E registration. Map disabled must preserve frozen GNSS and LIO event coverage, state association and trajectory behavior.
3. Map-2: map-first M vs initialized H, map replay then asynchronous matcher. No false lock on frozen negatives; verify local output and raw global correction. Require separate startup success and paired accuracy metrics.
4. Map-3: G/F/M and both initialization orders, joint GNSS/map integrity, source-age, association, map conflict and GNSS recovery. Assess common-source hold after controlled ablation.
5. Map-4: full/light inventory × continual/on-demand matching, cache and timing, independent scene and deployment qualification. Preserve reference masks; report coverage, precision, continuity, cost and all runs. No direct global feedback to LIO in initial releases.

## Map-0 first CI and R1

Map-0-B and C passed with [actual compact receipts](MAP0_FIRST_CI_RESULTS.json). A stopped at cross-run REST ZIP HTTP 401 before auditing. R1 resolves and checks every artifact metadata ID, run, name, digest and bytes, restores with the repository-established actions/download-artifact@v4, verifies all extracted file path/size/SHA256 identities via the locked tree hashes, and repeats the same audit only. It does not rerun B/C.

Map-0-A-R1 passed [run 51964046689](https://github.com/maizifei/slam-cloud-lab/actions/runs/51964046689). The downloaded CI receipt equals local exactly, all 13 extracted trees were verified, and the seed-free [scan index](scan-index.json) is retained here. [Closed construction receipt](MAP0_A_R1_RESULTS.json). The initial historical asset preparation is complete. Secondary-scene point-cloud overlap and map/reference independence remain pending. Full Map-0 can be invoked by a new full-run-request.json commit or workflow dispatch, core retry can be invoked independently.
