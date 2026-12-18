# Run13-RP2 — frozen native 1 Hz cross-scene regression

RP1-R run 50272214737 finished all twelve integrity-qualified replays. C11
alone meets the predeclared RP1 sequence-screening rule. C00/C11 control-point
3D RMSE (m): Construction1 .294234/.256188, Construction2 .139338/.121167,
Stadtgarten1 .729495/.349318. Stadtgarten1 correction max 1.008742/.171948 m.
These are earlier RTK-SLAM sequence regressions, not a product qualification.
No change to defaults. No change to estimator algorithm except existing
audited native 1 Hz rate adapter relative to RP1-R; gravity model remains local
diagonal and independent heading remains disabled.

RP2 has two parallel sequences: Campus06 (E2C historical conditional reference),
and Campus07 (C5 historical conditional reference; real ~178 s gap and
large prior recovery error). Neither is an untouched dataset. Campus06 older
E2C C00/C10/C01/C11 3D .876617/1.063206/.888963/1.081161 m, Z
.170660/.649148/.176354/.648521 m, lacked current exact callback receipt audit.
All four conditions are necessary to isolate tilt vs yaw (C01 as an alternative
if C11 is rejected); same pre/post walk, Hold/recovery, 50Hz/80ms/25ms.
Single warm job with exact native/ROS ABI cache; one actual native transport
fixture in each of four ROS domains with explicit 1Hz adapter before any raw
download. Matrix max-parallel 2 fail-fast false; each runner stages its own
one source recording, reuses converted bag across 4 cases, has 12GiB disk reserve.
C1 original inventory contains only three eligible <=15GiB Campus sequences,
all previously used; no claim of a fresh holdout. Select additional Campus07
for an independent-of-C06 sequence contrast, not independent truth.

Source/manifest, exact input audit vs prior E2C/C5 and ordered callback
receipts for both IMU consumers, LiDAR and GNSS are mandatory, Campus06 also
requires complete matching expected timestamp lists vs E2D-C and logical hash.
Campus07 input conversion counts 118266/5913/346; Campus06 125822/6291/373.
Accepted association <=25ms, full coverage, paired LIO <=2cm RMS; conditional
reference recomputed by existing RTK-only contract (no HF fit), same ENU
origin and identical reference coordinates at >=98% overlap vs prior aligned
reference; strict reference comparison additionally on 06. Compare metrics
only on paired reference epochs within each sequence. Byte-identical LIO
hashes recorded, not presumed; actual receipt and pair gates still required.
Report natural gaps and recovery. Screen candidate vs C00 3D/Z RMSE and max
adjacent world step with tolerance max(0.05m,10% baseline), as in C6. Distinguish
correction transform metrics from world steps; no pooled cross-reference score,
no promotion. Negative results are science, not a failed job. RP3 policy tests
remain conditional on reproduced mechanism and RP2 outcomes. Preserve Run14/15.

RP1-R retained gap results: Construction1 552.8s gap C00/C11 Z RMSE
.285/.261m, Construction2 461.3s .134/.109m. Stadtgarten1 109.0s gap
C00/C11 3D 2.162/.953m, 251.6s gap .746/.232m, 20s return
correction peak 1.009/.172m for the latter. Residual z error on that gap
.042/.131m, so tighter tilt can hurt; no new Hold/Recovery threshold yet.
