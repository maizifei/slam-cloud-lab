# Run13-E2A: independent mechanism attribution
E1-R2 repairs the SG1 integrity comparison separately; E2A makes no use of SG1 metrics. Test previously evaluated SG2 (native 10 Hz, 19 controls, verified terminal empty scan exclusion) and Campus06 (native 1 Hz, conditional ENU antenna reference, full trajectory). These are not untouched holdouts. No parameter search or new thresholds.

| Condition | Walk and post-lock policy | Vertical weight |
| --- | --- | --- |
| A00 | default (R5) | off |
| A10 | tight initial + tight post-lock (existing) | off |
| A01 | default | on |
| A11 | tight initial + tight post-lock (V0) | on |

All share Hold, recovery quality and hybrid clock. Rate adapter only for Campus. Four variants share one fresh converted bag per runner and byte checks within the runner. Pin original inputs and algorithms. No more than one dataset per runner; delete source after conversion in SG2 and after conversion of Campus, reserve 12 GiB. Reuse/build caches consistent with earlier workflow. Evaluation emits per-condition 3D/XY/Z, factorial contrasts and interaction, LIO repeatability, association integrity, and corrections; Campus emits gap/recovery/quality reports. Negative RMSE contrast is improvement, interaction is descriptive, not a statistical significance test. No final promotion until E1-R2 and E2A gates pass, and independent validation is scheduled.
