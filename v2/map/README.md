# V2-07 map-path repair

A1 is a bounded diagnostic, not a new qualified fusion profile. See [PLAN](../PLAN.md). The prior map was generated from Construction01; Construction02 is the reserved query. Freeze the original Run14 map and native relocation config, use v2 independent sensor bundle and runner-local CAS. Evaluate only after the two 90-second standalone startup replays. Same-start hypothesis is not global relocalization. No HF/GNSS online, no C truth accessible. The historical C output is a repeatability baseline, not a ground-truth trajectory.

If short repeatability is inadequate, diagnose startup and delivery before full repeat. Separately validate healthy map-pose tape + IMU in HF under the existing D-R1 precision gate, then introduce distinct local LIO and map absolute pose observations. B and C are not executable or promoted until qualification. Map/trajectory archives must not enter public Git; only compact provenance/config/metrics are archived.
