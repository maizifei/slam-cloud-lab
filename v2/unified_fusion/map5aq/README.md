# Map-5 AP-R1 / AQ / AR / AS

Parent 53268621210: AM 6/6, AN 2/2, AO 6/6 passed. AP failed before ROS bag build
due to circular import (AK entrypoint named replay); bound a unique runpy
entrypoint name, not baseline historical replay module. Same exact raw input,
same single horizontal noise floor 1.5 m, vertical 0.06 m unchanged.
AP-R1 scores on AM's exact common H-derived alignment and held-out epochs.

AN supports 218/225 and 156/163 geometry split passes, 5.72 and 4.09 cm
map-related reference RMSE respectively. Reference helps initial seed;
no formal accuracy, no independent map/truth certification. AQ uses actual
native H IMU/LIO CDR and locked AN accepted map poses, four reserved
witness/bootstrap rows, same frozen runtime and strict graph gates. Local
preflight schedule: campus 214, circle 152 factors before graph admission;
one 60 s mid-run gap in matched companion arm with 11 removed each. No
real-time matcher latency assertion. Actual map anchor, factor ledger, output
continuity and posthoc map-related reference scores including gap and recovery.
No map/ENU joint constraint or GNSS enabled for AQ.

AR: source-only map->ENU early 120 s yaw-translation and disjoint heldout.
Candidate native MAG GNSS strongly inconsistent with accepted map geometry
(local heldout ~140.8/69.5m horizontal); no qualified joint admission.
AS: Transition01 raw 75 missing ledger entries all final sigmas >10m,
573 buffered all <=10m. Source cap excludes 97 source fixes >10m, not a
core change. Raw CDR and timing of all retained GNSS identical. Never waive
factor ledger or infer a pass from warning absence. Score same AM cohort.
No HF algorithm source or production parameter promotion.
