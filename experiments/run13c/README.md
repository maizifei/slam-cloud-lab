# Run13-C: Campus natural GNSS degradation evaluation

## Frozen baseline and evidence
Run13-B3 (Actions 49429779810) passed both complete Open-sky sequences at 1x. HF antenna-reference 3D/XY/Z RMSE in metres: 01 = 0.21724/0.21145/0.04979; 02 = 0.15617/0.15171/0.03706. The reference is a conditional ENU antenna hypothesis, translated using the initial 30 seconds of Fixed RTK; no whole-trajectory alignment and no estimator tuning. Ground truth independence and RTKLIB causal processing are not verified.

## C1 (inventory)
- Campus split files z01..z33, z00 final, across three Kaggle datasets. Compare names and published lengths against Run13-A inventory.
- Parse central ZIP/ZIP64 directory lazily, and validate local headers plus CRC for each selected member. Prefer HTTP 206 validated byte ranges; if unsupported, cache at most two complete volumes, deleting them on eviction. No concatenation or full archive extraction.
- Extract GT, calibration, and RTK sidecars only. Report all candidate sequences, RTK quality, covariance, bounded Fixed gaps, approximate recording overlap, and reasons for ineligibility.
- Use provisional filename (China UTC+8) and conservative size-derived time bounds only for candidate selection; exact ROS bag timestamps are checked in C2.
- Select at most two full short recordings, using input quality/availability, a bounded natural Fixed gap and size limit, not HF accuracy.

## C2 (natural replay)
- Separate runner per candidate, same frozen R0 (tilt_hold_c1, Super-LIO gravity baseline, 1 Hz GNSS), same pinned sources and cache keys as B3.
- Revalidate volume inventory and central directory, verify sidecar SHA256/CRC, extract only selected raw bag and UBX. Keep 12 GiB reserve and guard raw+converted bag size before extraction. Delete archive volumes during extraction, raw bag after conversion.
- Preserve causal matching of available Fixed RTK to raw GNSS messages; report actual coverage separately so genuine outages are not mistaken for timestamp failures.
- Use exact bag bounds and common GNSS antenna point for conditional evaluation. Report actual natural gaps, Hold entry/exit, relative drift immediately before GNSS recovery, and 10 s post-recovery errors. Compare against raw Super-LIO locally anchored at outage entry using HF vs LIO orientation (not full-trajectory alignment).
- No automatic tuning or acceptance of a reference frame hypothesis without evidence. A successful workflow is not by itself proof of generalization or independent ground truth.

## C1-R1 finding
The first inventory returned all nine Campus bags using only 29.8 MB of validated HTTP 206 transfers. Short sequences 03/04/06/07 publish RTKLIB .pos instead of rtk*.txt; 05/08/09 lack a published RTK solution in the archive and require separate RINEX processing. Support .pos, preserve declared GPST/UTC semantics and covariance validation; do not substitute the ground truth as an input.
