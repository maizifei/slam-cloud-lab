# Run15 — Official Holistic Fusion reproduction

Status: Run15-A first gate. Date: 2026-12-17. Branch: experiment/run15-hf-official.
Reference: https://chatgpt.com/share/6b233fc5-35f8-83ec-badd-79815e4f342f
Paper: https://arxiv.org/html/2504.06479v2
Official repository: https://github.com/leggedrobotics/holistic_fusion
Official dataset folder: https://drive.google.com/drive/folders/1BYMc8L4chKCkwa-ZUEw0qruHFgPN2rn2

## Scope and isolation

- Main base 07c2cd2d6671294688097a2ca3bac8760f863a77; no changes to main, Run13 or feature/prior-map-fusion.
- Track A: run official ROS1 Noetic ANYmal and HEAP examples with official sensors and defaults, independently measured truth where available. This freezes current official code 6e2b3a8841d022552f83cfa90149ff2044645723, which is also the existing lab HF upstream version. It is not yet established as the exact paper-era revision.
- Track B: reproduce the same selected observations/evaluation with ROS2 Jazzy; no mixing of port effects and algorithm tuning.
- Track C: apply measured lessons to Super-LIO/RTK/IMU/map localization; retain Run11-C E2 baseline and Run14 separate.
- No proprietary data, credentials, raw datasets or Docker images committed; compact logs/metrics only. Do not call PGT comparison absolute accuracy. Mocap/reference is for evaluation only; no use as measurement or trajectory initialization unless an explicitly separate oracle ablation.

## Run15-A: two independent gates (launch now)
1. HF-08 ANYmal Indoor Seq.5: two exact Drive IDs in datasets.json, total 3,192,133,574 bytes. Download in a GitHub runner, verify provider-advertised exact size and ROSBAG v2 magic; compute SHA256, inventory message types/counts/times and candidate sensor/reference topics; verify overlap and report if default estimator inputs exist. Raw data is ephemeral (avoid evicting existing shared Actions caches).
2. Build official upstream Noetic Docker with source/auxiliary dependency revisions pinned and actual apt packages recorded; confirm ANYmal and HEAP packages resolve; run upstream HF core regression tests. No code patches. The only build-spec adaptation pins floating VCS dependency branches to observed commits; record diff.

Required evidence: inventory.json, probe.log, Python dependency versions, environment, upstream revision, dependency-pins.patch, Docker build log, package/version list, core tests log. A successful workflow proves only the A gates, not pose accuracy. If bag access, completeness, LIO topic availability, time/frame semantics, independent truth or build fails, investigate the corresponding gate before running accuracy.

## Follow-up gates
- Run15-B: HF-08 headless anymal_estimator_graph.launch with using_gnss_unary:=false, only after inspecting actual inputs; preserve original config, causal playback from overlapping startup window, capture timestamped optimized state and pre-integrated odometry separately. If precomputed LIO unavailable, explicitly reconstruct matching official frontend or label substituted frontend as a separate track. Verify measurement consumption, initialization, output coverage, time/frames and no NaN. Replay short, then full sequence.
- Run15-C: all five Indoor sequences HF-04..08; independent mocap reference. Confirm reference body/marker extrinsics, timestamps, coverage; report APE position RMSE/median/p95/max, absolute attitude error and RPE at specified intervals where 6DoF truth supports it, startup latency, continuity, coverage, runtime and repeatability. Publish both initial fixed alignment (when frames require it) and SE(3) aligned APE as distinctly named metrics; no scale correction; use identical masks and alignment policy across variants. Compare with per-sequence paper metric only after verifying formula, reference and configuration.
- Run15-D: Forest Hike / Seealpsee HF-01/02; ~65 GB/~61 GB originals require storage and selective replay planning. HEAP Construction/Navigation HF-10/11 with published measurements. Separate independent reference from fixed postprocessed trajectory (PGT) consistency and GNSS measurement consistency. Parkour HF-03 P1; RACER HF-09 P2 until public data verified.
- Run15-E: ROS2 Jazzy equality replay with same verified input, extrinsics, config and truth; only then Track C targeted optimizations.

The dataset manifest records observed public Drive metadata, not yet verified content. Seq mapping for hike, parkour and HEAP files is provisional until bag inventory and paper protocol match. Build tags/OS packages may change over time; record actual package versions and image digest, and freeze any subsequently used data SHA256 in the replay contract. No comparison to paper precision until actual trajectory and reference gate passes.
