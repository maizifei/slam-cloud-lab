# Map-5 AF / AG / AH (2027-01-02)
The alternate source run 53246144720 yielded three full native FPV2 candidates,
with 333.47/183.53/143.57 s right-antenna sub-1-m reported sigma support.
These are reported covariance, not truth. The two MAG4D failures were an
incorrect repository artifact lock path, not data evidence. The parking job
verified its archive but rejected the entry layout. Existing Transition00
horizontal-weak controls remain worse than LIO in the common diagnostic score.
Do not promote any GNSS/clock/lever setting.

AF: exact reacquisition against prior artifact + source SHA, full real native
Ouster/IMU frontend using historical C6 patched Super-LIO revision, direct
reliable ROS1-to-CDR streaming, callback delivery receipts, raw IMU/GNSS and
actual LIO CDR tape, uniformly selected timed scans. Preserve max_end as a
historical hypothesis and not a physical time calibration. New native
transport must pass delivery/continuity gates before further fusion.
AG: fix MAG4D inventory lock path and parking member qualification; no success
claimed unless actual native GNSS read completes.
AH: source-locked dual-antenna position consistency and official reference
diagnostic, early-only yaw/translation train and later holdout. Neither
baseline length nor reference is an independent GNSS calibration certificate.
Reference is never used for native replay or to fabricate GNSS. Prior Map-5-J
untransformed coverage screen did not admit the new sequences: map frame
identity remains unresolved. Do not force map factors or claim formal accuracy.
The next fusion run must use the exact accepted AF raw tape, preserve source
topic GNSS status/covariance, retain pure LIO and HF-H controls, and evaluate
GNSS constraints separately from independently validated map admission.
