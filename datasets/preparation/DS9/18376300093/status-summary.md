# Dataset qualification overview

Read-only, verified archive view. **No generic execution or accuracy promotion.**

Discovery: 8 datasets, 83 sequences, 44 provenance records.
Scoped receipts: 8 preparation, 6 native compatibility/frozen replays, 4 sampled geometry consumers, 3 candidate outcomes. Overlap is intentional.

| Dataset | Provider | Discovery sequences | Legacy routes | Prepared | Actual replays | Geometry | Candidates |
|---|---|---:|---:|---:|---:|---:|---:|
| rtk-slam | huggingface | 4 | 3 | 3 | 3 | 0 | 0 |
| msn-de | kaggle | 17 | 2 | 2 | 2 | 0 | 0 |
| i2nav-robot | onedrive-rclone | 10 | 1 | 1 | 1 | 0 | 0 |
| fpv2 | gdrive-rclone | 27 | 0 | 1 | 0 | 0 | 1 |
| mag4d | gdrive-rclone | 14 | 0 | 1 | 0 | 1 | 2 |
| jeplo | huggingface | 5 | 0 | 0 | 0 | 1 | 0 |
| koide | zenodo | 4 | 0 | 0 | 0 | 2 | 0 |
| tiers | unresolved | 2 | 0 | 0 | 0 | 0 | 0 |

Discovery, preparation, actual scoped replays, sampled geometry and candidate preparation are separate and may overlap for a sequence. Null means no verified receipt indexed in this layer, not necessarily unavailable. No dispatch or multi-dataset accuracy aggregation is performed here.
Reviewed operation labels require exact reviewed dispatch requests and adapter-specific gates; they do not authorize arbitrary execution.
