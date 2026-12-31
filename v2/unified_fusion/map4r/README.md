# Map-4R — evidence closeout, cross-dataset transfer, independent pair intake

Status at submission: Map-4Q run 52943431551 completed successfully (12/12 jobs); R is a new diagnostic stage, not a production promotion. The exact 12 Q artifact ZIP digests, metadata and extracted trees were verified before closeout. The input locks include previously qualified historical archives, not moving branch/latest aliases.

## Q disposition and local R preflight

| D07 schedule | Attempts | Actual MapAbsolute | Coverage | Max map-factor outage (s) | Max HF output gap (s) |
|---|---:|---:|---:|---:|---:|
| Full rate | 727 | 620 | 85.28% | 5.000 | 0.050882 |
| 30 s controlled blackout | 697 | 594 | 81.71% | 32.000 | 0.050882 |
| Adaptive | 677 | 580 | 79.78% | 13.990 | 0.050882 |

All three: identical real IMU/LIO input and 8212 actual buffered LIO source epochs, zero GNSS factors, zero deadline and LIO reject, all published map factors acknowledged. Blackout: 15/0/579 map factors before/within/after the source-time window; the first post-window accepted source epoch was 0.000079156 s after the window boundary, **not** measured computation/processing latency. Controlled reentry passed. Adaptive reduced attempts by only 6.88%, actual measured total matcher time by 6.17% on separate runners, and exceeded the 6 s outage gate. Do not promote adaptive; retain full-rate for further diagnostic work.

The local R schedule scorer independently checked 727 common source epochs with one frozen nominal map anchor and both reference body-frame hypotheses. Under reference-as-IMU only, all-epoch nominal 3D RMS (m) for LIO/H/full/blackout/adaptive: 0.6182/0.4136/0.0842/0.0844/0.0844. Within the 30 s window (30 epochs): 0.1134/0.3550/0.0585/0.0697/0.0592. At first five seconds of recovery (5 epochs): full/blackout/adaptive 0.0985/0.1032/0.1015. Reference is post-replay only; uncertified frame/CRS/physical calibration prevents formal accuracy claims. These are not fitted trajectory scores.

D07 IMU numeric/timing normalization matches M; median acceleration norm under the declared 9.80665 g-to-SI conversion is 9.91 m/s². Static proxy and numeric parity are not physical calibration. D04 bounded local recovery: 2/2 synthetic controls recover uniquely with qualified reference; natural loss 1/19 unique without a qualified reference, 0/12 reference-qualified natural probes yield a unique solution. No runtime admission. D04 GLoc exact package local verification passed 21 queries, 63 unique raw clouds and causal relative transforms, no absolute initial seed and no reference.

D07 GNSS: 823 standalone observations. Local preflight horizontal GNSS-vs-LIO chord-length difference RMS 0.921/4.480/8.448/14.294 m at 1/5/10/30 s; 687/812 ten-second pairs exceed the diagnostic 0.5 m + 10% rule. Not a calibrated quality/error measurement. Unverified lever, clock, tilt and reference/CRS remain; earlier heldout map/GNSS residual was 72.827 m. Other MAG4D historical receipts: circle_06 submitted 0/1288 GNSS fixes; campus_01 reported 1099/1204 and heading lock under an unverified zero-lever assumption. Keep D07 GNSS disabled, no new joint admission.

Construction RTK-SLAM full and normal-priority-26 maps have previously demonstrated actual 5864 LIO, 1117 GNSS, and 547/543 map factors with coverage gate pass. R local offline transfer preflight verified all 562 native CDR XYZ hashes per map and all old rejects plus 13 deterministic accepted scans per map. Full 15 rank rejects; N26 17 rank and 2 split rejects. None were support-only eligible. Zero additions/losses on checked rows; full cloud verification in R uses the same geometry and archived causal seeds, not new HF factor admission. No weakening of rank/split guards or repeated live replay just to manufacture gain.

## Parallel R execution

Nine independent initial jobs: Q receipt closeout; D07 nominal schedule/outage score; Construction full and N26 all-epoch shadow transfer; MAG4D GNSS motion diagnostic; D04 GLoc reference-free input integrity; Stadtgarten Seq1 raw LFS metadata; Seq2 raw LFS metadata; independent official survey control geometry. Tenth job depends only on the last three and emits an intake disposition. Stadtgarten picks Seq1 as source map only and Seq2 as reserved query only. Metadata screen does not claim raw payload validation or map overlap; historical C3 strict passes do not prove map localization. Actual large source replay, source-only map/georeference, and independent query replay must subsequently pass before fusion admission.

## Frozen boundaries

No HF core, adapter, sensor transform, GNSS/map gating policy, baseline workflow or existing R4 / C3 17-sequence result was modified. No formal localization accuracy or promotion; no query reference enters runtime. Shadow transfer and survey tasks are intentionally not live HF runs. Stored local and prior Q compact reports in evidence/; no raw sensor, map or reference trajectory added. R cloud jobs are pending at commit and may yield negative eligibility/failure evidence.
