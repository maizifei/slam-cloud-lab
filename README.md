# SLAM Cloud Lab

Public-data-only cloud experiment workspace. Do not upload proprietary source, local logs, credentials, or private datasets.

## Workflows

- **Runner smoke test**: `.github/workflows/runner-smoke.yml`. Probes Ubuntu hardware, GitHub upstreams, Hugging Face metadata and ROS package endpoint. The initial run confirmed compute, upstream access and artifact upload; the direct HTTPS ROS endpoint check failed with a certificate hostname mismatch. The separate Jazzy container dependency preflight subsequently passed. Do not disable TLS verification.
- **ROS2 Jazzy build**: `.github/workflows/jazzy-build.yml`. Uses official `ros:jazzy-ros-base` container. Changes to this workflow trigger the full build; manual runs with `build_algorithms=false` perform dependency preflight only. Manual Run workflow with `build_algorithms=true` builds GTSAM 4.3.0, Livox SDK2, Livox ROS driver2, upstream HF and Super-LIO. Build is not yet validated. No full dataset is downloaded and no fusion adapter is implemented.

## How to run

Open Actions, select the ROS2 Jazzy build workflow, click Run workflow on main, and select build_algorithms. Inspect job logs and download the evidence artifact. Start with preflight if diagnosing dependency access.

HF and Super-LIO commits are pinned in the workflow. Livox dependency revisions and image version are recorded or resolved at run time; pin these before formal benchmarking. Runner filesystem is ephemeral; workflow artifacts contain evidence, not a persistent development installation.

## Next milestone

Once independent builds succeed, implement a dataset adapter and HF fusion node/configuration, validate a short Construction Hall Seq. 2 replay, and then benchmark the full sequence. Keep the same timestamps and calibration. This repository currently contains infrastructure only, not a completed fusion system.
