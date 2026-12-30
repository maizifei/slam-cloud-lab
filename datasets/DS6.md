# DS-5 closeout and DS-6 qualification

Branch: feature/dataset-infrastructure. The algorithm and conversion implementations are frozen; data infrastructure is separate from benchmark promotion.

## Completed DS-5

- Actions run [52772813671](https://github.com/maizifei/slam-cloud-lab/actions/runs/52772813671), 10/10 successful jobs; checkout 6a73b422b0f7ad48e134e59c0056ada98fc29462.
- Nine ZIPs checked against recorded SHA256; 27 compact JSON members independently hashed and archived in [preparation/DS5/lock.json](preparation/DS5/lock.json).
- RTK-SLAM construction_seq1 and stadtgarten_seq1 and MSN-DE campus06 passed verified source/normalization, cold publication, warm CAS restore, actual unprivileged readback of sensor/calibration-only view. No remote call on restore. Storage is runner-local; durable raw cloud cache not implied.
- Together with the DS4 results: all six legacy data recipes verified; FPV2 legged_transition00 remains sensor-only, MAG4D library_day_fwd_03 remains a candidate LIO bundle.
- Map/GLoc read-only asset views: D07 32 queries, JEPLO 24 (17 labeled), Koide outdoor 24 (23 labeled), Koide indoor 24 (23 labeled). D07 hypotheses and registration-derived/unverified references are not independent ground truth. These are sampled geometry, not a full-sequence claim.

## One evidence entry point

```bash
python -m datasets.preparation verify-all
python -m datasets.preparation list
python -m datasets.preparation resolve --dataset msn-de --sequence campus_06
```

The legacy `verify` action remains a DS4-only verifier for backward compatibility. `verify-all` checks all eight prepared cases, including six legacy recipes and two candidates, plus four asset handoffs. The discovery catalog remains the broader 8-dataset / 83-sequence index; preparation is not admission. Tests reject altered hashes, evaluator data in consumer inputs and candidate promotion.

## DS-6 tasks (independent workflows)

| Task | Route | Acceptance scope |
|---|---|---|
| DS6-A | RTK construction_seq2 and MSN campus07 | Explicit frozen B1 native transport + actual full replay, callback and association gates, evaluator score with original scope. Not a new algorithm baseline. |
| DS6-B | Archived evidence and frozen fence | Unified evidence verifies, fail-closed tests pass, immutable source/algorithm paths unchanged. |
| DS6-C | D07, JEPLO, Koide outdoor, Koide indoor | Real geometry decode from the immutable, read-only view, no reference exposure; point count/finite XYZ only. |
| DS6-D | FPV2 ugv_transition00, MAG4D campus_day_fwd_01 / circle_day_fwd_rev_06 | Reproduce pinned source/quality and candidate preparation, differentiate decoded GNSS observations from eligible fusion observations. No formal RTK admission, no accuracy. |

All new workflows launch independently on the reviewed branch push. They do not change the original 17-sequence evaluation baseline, historical evaluation references, frozen data recipes or main. A successful preparation or geometry job is not permission for generic benchmark execution. Full new replay metrics require review of actual result receipts; no predicted score is recorded here.
