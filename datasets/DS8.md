# DS7 closeout and DS8 explicit request-selected execution

## DS7 actual cloud results

All 8 jobs passed in four independent workflows from c28d6f5c42bbdf35fa5ce95d753cd873e4894950:
- DS7-A [52864935651](https://github.com/maizifei/slam-cloud-lab/actions/runs/52864935651): 4/4 (plan and three full native compatibility replays).
- DS7-B [52864935648](https://github.com/maizifei/slam-cloud-lab/actions/runs/52864935648): 2/2 evidence and frozen fence.
- DS7-C [52864935695](https://github.com/maizifei/slam-cloud-lab/actions/runs/52864935695): 1/1 reviewed routing plans.
- FPV2 R1 [52864935663](https://github.com/maizifei/slam-cloud-lab/actions/runs/52864935663): 1/1 fresh locked cold decode plus exact transport endpoint and payload parity.

Seven compact ZIPs verified and 46 selected members archived under [preparation/DS7/lock.json](preparation/DS7/lock.json). Raw sensor, per-observation positions, estimated trajectories, and evaluator-only reference payloads are not committed.

| Native case | GNSS buffered | LIO buffered | Evaluation scope |
|---|---:|---:|---|
| RTK Construction Seq1 | 1651 | 7271 | 16/16 sparse official control points, 3D RMSE 0.294238 m |
| RTK Stadtgarten Seq1 | 8225 | 15778 | 36/36 sparse official control points, 3D RMSE 0.746253 m |
| MSN Campus06 | 287 | 6279 | Conditional antenna reference, 582 samples RMSE 0.876108 m; 326 fixed-associated samples RMSE 0.478598 m |

Exact sensor callback gates, reference isolation, zero association and buffer rejections, and frozen algorithm revision 042ed37914c387ba1b189786db3a2f1afbf44b94 passed. The two regenerated RTK SQLite files differ bytewise; all other locked payload and semantic gates passed. MSN matched the archive DB hash. DS7 is a new scoped compatibility replay: callback expectations are extracted from current verified DB, not a claim of historical header-stamp parity. C00 scores are scope-specific and not additional paired pure-LIO results.

FPV2 ugv_transition00: 159 left, 209 right accepted GNSS candidates, exact original payload SHA256 and exact decimal-string endpoint parity. Fresh decode passed; historical sample verification is separately marked data_preparation_pass=false. GNSS-only candidate—not actual LiDAR/IMU conversion for this sequence, hardware clock/lever arm or ground-truth qualification, or HF admission.

## DS8 structure

- DS8-A: actual reviewed request-selected native execution with separate DS6 historical and DS7 compatibility adapters. One selected MSN Campus06 full replay validates the dynamic route.
- DS8-B: archive verification and frozen fence.
- DS8-C: actual requested geometry subset (D07, Koide indoor), exact DS6 compact receipt semantic parity, no registration algorithm or accuracy.
- DS8-D: isolated i2Nav Building00 cold compatibility experiment (not historical B2 recovery); explicit original DS4 archived conversion and core payload gates and original B2 evaluator. No historical full payload parity.

The `datasets/requests/DS-8-dispatch.json` request is the sole CI matrix source for the new native/geometry workflows. The plan parser requires exact schema, canonical/alias IDs, verified receipt, matching profile or map/query session and duplicate rejection. It selects reviewed operation-specific routes; neither arbitrary algorithms nor candidate fusion are dispatchable. The offline `plan` action does not launch jobs. CI repeats the gate before processing each row. Request and underlying receipt identities are persisted.

```bash
python -m datasets.preparation_ds7 verify
python -m datasets.dispatch plan --request datasets/requests/DS-8-dispatch.json --out /tmp/ds8-plan.json
```

The [onboarding template](templates/DATASET-ONBOARDING.md) complements the registration SOP and identifies source/calibration/reference and evaluation gate gaps. Do not edit immutable v2 or historical baseline files. DS8 has no main merge or formal accuracy promotion.
