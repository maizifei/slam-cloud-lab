# Run13-E2B: rotation vs post-lock translation, fixed common timing
E1-R2 all 87 control points across four RTK-SLAM sequences completed: V0 .285 m vs R5 .645 m pooled 3D RMSE; promotion false. E2A SG2 clean: default .878, tight .365, default+vertical .899, tight+vertical .356. E2A-R Campus06: default .879, tight 1.209, default+vertical .888, tight+vertical 1.224; only A01 (vertical only) had one association rejection. Remaining reject has both neighboring state offsets >25 ms (55.62ms interval). Input bag message timestamps p99 12.024 ms/max 49.104 ms, not necessarily IMU header intervals. Do not claim production fix or promote.

Four conditions, **vertical OFF** to isolate Walk; identical hybrid Hold/recovery; initial translation always default. Rotation means all roll/pitch/yaw components; translation means all three post-lock components.
| ID | initial/post rotation | post-lock translation |
| B00 | default | default |
| B10 | tight | default |
| B01 | default | tight |
| B11 | tight | tight |
Default R=[.005,.005,.01], T=[.03,.03,.05]; tight R=[.0001,.0001,.001], T=[.003,.003,.005]. Common 80ms delay (both LIO/GNSS), 200Hz IMU with every fourth sample nominal graph state (20ms), no widening of 25ms audit. State cadence changed from 5 to 4 so E2B must have fresh matched controls, not directly treat prior E2A as same experiment. Compare within each dataset only. No parameter search or performance-guided retries. Keep raw sensor stamps/trajectory. 
Each dataset separate runner, one converted bag, four conditions; disk reserve 12GiB. Verify Campus logical input fingerprint vs E2A-R; RTK pinned original SHA, canonical converted fingerprint. Report recording and CDR IMU header intervals separately, actual graph-state median/max intervals, factor association deviations, full trajectory coverage, same origin and LIO. Strict zero rejects and no buffered outside 25ms; retain evidence if failed. Conditional Campus reference is NOT independent certified truth. Separate future roll/pitch vs yaw only after clean endpoints / observed contribution. Neither used scene is untouched holdout.
