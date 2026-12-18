# Run13-E2D-B: gravity-aligned reference walk on SG2

## Gate A passed
Run 50185189522 at d4f28546fa9368d45649746c59aac97804eb4afe, artifact 17178196169.
Independent artifact SHA256 b82ad4cf397ecf1fe3bb88334a897cae65d8786f04bce46a7d35856988faa312 matches GitHub; 25 files.
CTest 1/1: real GTSAM BetweenFactor geometry passes level equivalence, SPD,
covariance reconstruction, centered displacement, pure world yaw/tilt costs,
global yaw/translation invariance, default behavior and invalid inputs.
Eight ROS2 packages built and adapter synthetic self-test passed; native and ROS
caches saved. No dataset replay or accuracy claim in A.

## B experiment (same complete Stadtgarten Seq.2 input as E2C-R2-R2)
| Case | Rotation noise model | Tilt sigma rad | Heading sigma rad |
|---|---|---:|---:|
| D00 | local_diagonal | .005 | .01 |
| D10 | local_diagonal | .0001 | .01 |
| D20 | gravity_aligned | .005 | .01 |
| D30 | gravity_aligned | .0001 | .01 |

Both pre/post lock have identical walk values per case and translation remains
.03/.03/.05 m. All other settings from E2C-R2-R2 preserved (50 Hz state, 80 ms delay,
25 ms association, native 10 Hz GNSS, recovery and Hold clock). 1x playback.
D00/C00 and D10/C10 rendered parameters are identical except output path and
explicit local model. Runtime-only adaptation of existing audit/replay scripts
changes IDs and factorial effects, not receipt/association/projection gates.
The A patch and source pins are reused unchanged, and geometry tests repeat.

## Evidence and acceptance
Same verified source and projection, 175191 exact HF and LIO IMU receipts,
8643 exact LiDAR and 3541 exact GNSS receipts; 4-second ready gate; all old
association, control-point coverage, origin and finite trajectory checks retained.
Additional strict requirement: four LIO trajectory SHA256s must be equal;
historical LIO SHA and comparison reported. Historical local controls are
required to reproduce parameter parity, paired LIO >=98% / <=2 cm RMS, each
control RMSE delta <=2 cm, max world step delta <=5 cm, identical Hold/recovery
events and reference key pairs, and 36 actual walk edges. These are regression
guardrails (not a claim of production precision).
For each actual optimized unconstrained r-r BetweenFactor: one covariance row
per diagnostic edge; actual 6x6 covariance symmetric positive definite, eigenvalues,
expected gravity-axis covariance, zero cross block and unchanged translation,
posterior whitening reconstructed from logged residual. Match each gravity
creation axis to actual submitted key pair, require no gravity axes in local model
and observable nonzero off-diagonal entries in gravity model. Record all edges,
inclination, world-yaw cost ratio, and Hold/recovery event changes. No inferred
absolute attitude accuracy. All failures keep evidence and prevent promotion.
Compare main effects tilt-local D10-D00, tilt-gravity D30-D20,
gravity-default D20-D00, gravity-tight D30-D10 and interaction, for control RMSE
(3D/XY/Z), correction, world steps and RTK gaps. E2C C01/C11 are historical
tight-yaw context, not part of the B factorial. SG2 only; C next cross-scene before
any default change. No new independent yaw observation in B.

Local preflight: runtime preparation, Python syntax, Bash/YAML syntax, rendered
matrix / historical parity, numerical audit selftest and parser fixtures using
retained E2C edges with explicitly synthetic covariance/axis rows. Fixtures do not
prove real online factor application; that is B's purpose.
