# FPV2 C6 delivery baseline

Status: candidate benchmark, not executable catalog admission. Branch: `feature/v2-06-c6-a-fpv2-inventory`.
Preserve historical C5 registry and main catalog; no merge or execution authorization.

## Entry points
- c6a-source-inventory.json: 27 archives, Drive IDs, sizes, MD5 and SHA256 metadata; 285841337605 bytes. Six new payloads verified; historical two retain their original evidence.
- c6-d1-locks.json: native bag hashes and topic inventory.
- c6-d2b-receipts.json / c6-d2br2-receipts.json: ROS1 to ROS2 semantic readback, original timestamps, LiDAR and Ouster IMU only.
- c6-capability-registry-candidate.json: eight candidate cases; c6_registry.py regenerates it.
- EXTRINSICS.md / c6-extrinsics-lock.json: calibration evidence and unresolved physical lever.
- c6-fusion-profile-candidate.json: frozen recorded-LIO HF profile; verify_c6_fusion_profile.py checks evidence.
- c6-f2a2-e2-receipt.json / c6-f2b2-receipt.json: short and full conditional paired evaluation.

## Reproduce and inspect
From repository root, Python 3:
```sh
python3 v2/data/fpv2/verify_c6_fusion_profile.py
python3 v2/data/fpv2/c6_registry.py /tmp/fpv2-registry.json
cmp /tmp/fpv2-registry.json v2/data/fpv2/c6-capability-registry-candidate.json
python3 v2/data/capability_preview.py --registry /tmp/fpv2-registry.json --profile lio_runtime
python3 -m unittest discover -s v2/data -p 'test_*.py' -v
```
Preview is not permission to execute. Existing branch-specific workflows are historical reproducibility recipes, not v2 immutable request admission. To repeat a run use GitHub Actions re-run where artifacts and secrets remain available; otherwise create a new isolated reviewed workflow/request with explicit pins. Do not mutate historical receipts.

Data source: Google Drive folder 1PYhnf3PlY5r0hbyzWDGTUTPxRMl6SYa-, rclone remote gdrive, root FusionPortableV2_dataset_release, secret GOOGLEDRIVE_RCLONE_CONFIG. Verify locked archive size/MD5/SHA256 and extracted bag hash before normalization. Do not commit raw data or credentials. Six archives exceed existing 16 GiB provider limit; disk/extraction qualification remains necessary. ROS2 Jazzy Ubuntu 24.04. Reference data evaluator-only.

## Evidence index
| Stage | Actions run |
|---|---:|
| Metadata preflight | 51527467148 |
| Calibration/reference audit | 51529190517 |
| Native discovery | 51532662306 |
| Semantic audit | 51545022225 / 51546689922 |
| Normalization | 51550848809 / 51553436539 |
| Full LIO | 51570795826 / 51573906357 |
| Conditional reference | 51586788800 |
| GNSS quality | 51589994412 |
| Lever transfer | 51593191439 |
| Extrinsics | 51597553838 |
| Association repair | 51741442350 / 51748824167 |
| Short paired accuracy | 51754745776 |
| Full fusion | 51754956709 |
| Full accuracy/outage | 51762795373 |
| Fusion profile | 51763913045 |
| Registry | 51764302380 |

Run links: https://github.com/maizifei/slam-cloud-lab/actions/runs/<run-id>

## Full sequence conditional position baseline
ugv_transition00, 7814 common reference points, 483.64 s support; 385.731 s after last accepted GNSS. Independent per-arm SE3 fit; outage fit frozen before outage.
| Arm | Full 3D RMS m | Outage 3D RMS m | Outage vertical RMS m |
|---|---:|---:|---:|
| Pure LIO | 0.163456 | 0.239125 | 0.150148 |
| LIO+IMU+HF | 0.168164 | 0.290088 | 0.221416 |
| GNSS zero lever | 1.163585 | 2.874112 | 0.090403 |
| GNSS candidate lever | 0.150105 | 0.188814 | 0.072683 |

## Extension and admission
Eight runtime/conditional position candidates; 19 metadata-only remaining. Six new sequences max_end passes, grass01 max_start fails. One recorded-LIO fusion candidate. No independent accuracy, formal A/B/C, LIVO or map admission. Candidate lever estimated using same sequence; reference point, clock, causal quality association and physical lever frame unresolved. No live LIO+HF validation. Future formal admission requires v2 bundle contract, qualified calibration/reference and frozen recipe, immutable request and ledger evidence; do not use candidate identity as bundle contract key. Prioritize new sequences and independent calibration rather than further tuning this baseline.
