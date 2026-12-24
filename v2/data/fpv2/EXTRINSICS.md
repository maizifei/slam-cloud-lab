# FPV2 C6 extrinsics evidence closure

Scope: ugv_parking03 and ugv_transition00 only. No promotion into executable catalog. See [machine-readable lock](c6-extrinsics-lock.json).

## Evidence
- Native semantic audits: runs 51545022225 and 51546689922.
- Calibration payload audit: run 51529190517.
- Official audit: [51597553838](https://github.com/maizifei/slam-cloud-lab/actions/runs/51597553838), artifact 17773465364.
- GNSS lever transfer: [51593191439](https://github.com/maizifei/slam-cloud-lab/actions/runs/51593191439), [receipt](c6-f1d-receipt.json).
- Official [dataset](https://fusionportable.github.io/dataset/fusionportable_v2/), [calibration](https://fusionportable.github.io/dataset/fusionportable_v2_calib/), [paper](https://arxiv.org/html/2404.08563v2).

## Transform contract
T_A_B maps B coordinates into A, meters, row-major homogeneous matrix. I=ouster00_imu, L=ouster00, C=frame_cam00, B=body_imu, P=leica_marker. T_I_L=inverse(T_L_I); T_I_P=T_I_L*T_L_C*T_C_B*T_B_P. Both UGV sequences have identical stable native TF chains. The lock preserves full rotations, not just translations. YAML/TF numerical equivalence remains unverified.

GNSS antenna lever candidates are in the LIO output pose frame, not yet verified as I. Left [-1.484057837821375,0.25911097668348526,-0.4589523482902606], right [-1.5658688987237988,-0.2759858499340761,-0.2892896335764902]. Zero lever is a control, not physical calibration. 3DM device origin is not antenna phase center. No dual-heading admission.

## Evaluation contract
Use scan_end/ns as documented; max_end candidate runtime passed; point offset origin implementation check remains open. Tracker position measurements are spatially independent of GNSS, but SLAM-assisted time alignment is not fully independent. Published TUM reference point remains unverified: do not silently assume prism or body. Evaluate explicit point hypotheses separately, never choose by lowest error. No reference enters estimator. Formal accuracy admission stays false. INS references are conditional for GNSS fusion.

## Next gate
F2-A1 verify actual LIO/HF pose frame and lever direction, quality association and GNSS covariance, ENU initialization. Permit exploratory zero/frozen lever comparisons only. Formal benchmark admission requires reference-point and calibration provenance closure. Do not modify historical baselines or main branch.
