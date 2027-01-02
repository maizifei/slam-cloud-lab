# Map-5-Z / AA / AB

Parent 53231001690: 9/9 executed. MAG4D 1 Hz standalone both scenes produced no heading lock or GNSS graph factors. FPV2 20/40 m spans and recovery still degraded horizontal W diagnostics. U-R1 fixed train-only hypotheses met small retrospective heldout thresholds but hit both time and lever limits; no physical calibration. Y projected native coordinates to UTM52N without fit, not an admitted CRS.

- Z five independent actual 1x frozen HF replays: lever only, clock only, both, horizontal 1m sigma floor only, both plus floor. Same native IMU/LIO, original source G and W score cohorts. Clock hypothesis modifies GNSS stamp by -200ms only (all other CDR and original record timestamps exact), archive per-event original/derived hashes. Existing profile, association budget, heading gate unchanged. No assertion that clock or lever is calibrated. Same W reference diagnostic never fits per arm. Native covariance retained; min-sigma config floor not a new dataset calibration.
- AA: UTM52 hypothesis, fixed clock grid and rigid/scale alternatives trained on first 40% of same supported cohort, scored on disjoint remainder. Report actual V-R1 heading gate counts. Scale is nonphysical sensitivity only, no factor admission.
- AB: reconstruct existing U-R1 map-to-ENU fit from archived residuals, verify M schedule against georef validation availability and disjoint epochs. Not a new fit and not an online or independent formal certificate. No invalid joint factor insertion.

No HF core, adapter binary, Super-LIO, native sensor data, formal gates or main baseline changes. Outputs are diagnostics and must not be promoted based upon test-set results.
