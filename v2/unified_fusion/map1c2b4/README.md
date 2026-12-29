# Map-1-C2-B4: locked, sparse checkpoint accuracy

B3-M-R1 (52439289698) passed all five jobs. H2/M025/M050 have identical sensor CDR. Both map arms admitted 547 of 547 archived real-map observations, 5864 LIO factors and zero GNSS factors. Neither is a live frontend measurement or a calibrated covariance. The archived B3 receipt and exact archive/extracted-tree locks are persisted in this directory.

B4 is evaluator-only: no ROS replay, build, graph changes, query-ground-truth fitting or GNSS replay. The official Construction Seq1/Seq2 survey CSVs are pinned by repository revision and content hashes in the inherited Map-0 lock. The frozen Seq1-only gravity-aligned survey transform uses 8 fit controls and 8 disjoint validation controls. Its heldout 3D RMSE is 0.1313 m. All evaluated Seq2 controls are sparse base-center samples, not a continuous trajectory ground truth. Nine of 16 control IDs were not used for the survey transform fit; this does not imply nine unseen physical scenes.

LIO uses the source locked numeric tape and B1 reference-free map-to-recorded-LIO binding. The three HF arms use one common frozen map-to-world binding from M025, with M050's independently realized binding checked to agree within 1e-5 matrix-element difference. H2's pre-map gauge consistency was already verified in the paired result. Position plus quaternion SLERP at the exact survey timestamp, then apply the fixed IMU-to-base-center lever arm (-0.073,-0.023,-0.172 m) and locked transforms. Endpoint max 100 ms (inherited survey association contract), total bracket max 150 ms; no extrapolation. Minor norm error in the raw source quaternion (<2e-4) is normalized by Rotation, and each exported LIO pose is checked against it (1 ns export timestamp rounding, 2e-8 m, 1e-6 rad). GNSS source timestamps only define the 461.4 s observation gap for evaluator stratification; they do not enter any estimator or alignment.

Local evaluation (all 16 controls; metres):

| arm | horizontal RMSE | vertical RMSE | 3D RMSE |
| --- | ---: | ---: | ---: |
| LIO | .0754 | .1105 | .1337 |
| H2 | .7121 | .3553 | .7958 |
| M025 | .0457 | .1350 | .1426 |
| M050 | .0522 | .1192 | .1302 |

M050 improves 3D RMSE vs H2 substantially, but only marginally vs LIO. Both map arms improve horizontal RMSE vs LIO, with vertical tradeoffs. On the 13 controls in the source GNSS observation gap, 3D RMSE is .1445/.7228/.1549/.1403 m for LIO/H2/M025/M050 respectively. No choice of production weight or statistical generalization is justified. B4 integrity pass is not a production accuracy gate. CI independently restores exact artifacts and reproduces local results within 1e-6 absolute tolerance. Run C3 source preflight only after checking B4 CI: separate causal physical map-to-ENU registration from survey reference; check origin, height datum, GNSS lever arm, replay time and startup binding; then paired LIO / HF / HF+GNSS / HF+Map / HF+GNSS+Map with matched sensor CDR and frozen configurations. Maintain GNSS off for map-only arms. Investigate H2-vs-LIO loss independently. Freeze R4, original 17-sequence baseline, HF core and production defaults; no promotion.
