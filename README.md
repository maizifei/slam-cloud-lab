# SLAM Cloud Lab

## Dataset infrastructure / 数据集管理入口

- [Datasets](datasets/README.md): current registry, onboarding and data contracts.
- [Dataset catalog](datasets/CATALOG.md): sequence-level evidence and capability status across branches.
- [Legacy V1 registry](datasets/registry.json) and [V2 execution catalog](v2/data/catalog.json) remain frozen compatibility inputs; discovery does not imply generic execution admission.

Public-data-only experiment repository. Never upload proprietary code, logs, credentials or datasets.

## v2 architecture upgrade (2026-12-20)

- [Architecture task plan](v2/PLAN.md) — development status and acceptance evidence.
- [v2 execution and archival guide](v2/README.md) — immutable requests, frozen recipe validation, plan/receipt and recovery.
- [Durable experiment ledger](https://github.com/maizifei/slam-cloud-lab/blob/evidence/v2/v2-ledger/INDEX.md) — run attempts, artifact manifests and compact evidence.

The existing v1 benchmark entrypoints and frozen algorithms remain available. Use the v2 request interface for new control-plane validation and qualified frozen recipe executions.

## Build and experiment

The Jazzy build workflow compiles pinned HF and Super-LIO plus GTSAM 4.3.0 and Livox SDK/driver. The previous upstream build passed (run 48490403491). This revision adds the experimental ROS2 adapter and a real-data replay pipeline; its runtime validation is pending.

Pushes touching the build workflow, adapter, scripts or RTK-SLAM configuration trigger build, synthetic motion-heading check, download of public Construction Hall Seq. 2, short 180-second replay, then full replay at 1x, 3x and 8x if the previous gates pass. Manual runs can disable dataset download or build. Results and logs are saved as Actions artifacts, not committed to Git.

Adapter uses scan-updated absolute Pose3 in a distinct LIO reference frame with HF alignment optimization, stationary IMU startup, causal yaw+translation alignment of HF antenna trajectory to GNSS fixed positions, and position factors in HF world after lock. Exported ENU trajectory refers to the base center. No offline smoother in baseline. No control points used in estimation. All noise and heading thresholds are provisional, not calibrated.

The converter validates raw CDR using driver2 message structure, checks selected point fields, preserves header and bag timestamps, normalizes IMU to SI and uses official RTK quality sidecar to admit fixed-only GNSS. A raw full bag is downloaded once; camera and duplicate point cloud topics are not rewritten.

Results must pass actual runtime gates; the presence of a YAML file or a successful compile alone is not evidence of estimator performance. Check logs and association coverage before comparing checkpoint RMSE. The first pass stops at a failing gate.

## Entry points

- .github/workflows/jazzy-build.yml
- adapter/rtk_hf_adapter
- config/rtk_slam/experiment.yaml
- scripts/convert_bag.py, scripts/replay.sh, scripts/evaluate_online.py

## Three-dataset benchmark registry (2026-12-19)

See [datasets/README.md](datasets/README.md) and [registry.json](datasets/registry.json) for the locked RTK-SLAM, MSN-DE and i2Nav-Robot sources, code snapshots, adapter contracts, historical baselines, and parallel benchmark entrypoint. Existing experiment branches and workflows are unchanged.
