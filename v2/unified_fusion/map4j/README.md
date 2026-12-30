# V2 Unified Map-4J (diagnostic, not promoted)

## Map-4I closeout

Run 52768876972, commit `7d1ea52fb7e5827fe39c6032d9797b524a285dcd`: nine successful CI jobs. All three H/M pairs passed common CDR, delivery, callback, runtime and LIO factor gates. No GNSS entered those graphs.

| sequence / policy | actual map factors / eligible | nominal LIO / H / M RMSE (m) | edge-inclusive longest factor outage |
|---|---:|---|---:|
| D03 / HF always | 12 / 75 | 1.7476 / 1.8428 / 1.8377 | 58.007 s |
| D04 / HF always | 103 / 676 | 22.0309 / 20.6102 / 13.4846 | 576.265 s |
| D04 / ack then HF | 103 / 676 | 22.0309 / 20.6102 / 13.2475 | 576.265 s |

D04: 5118 LIO factors in each M arm, natural IMU output gap 0.9358 s; previous Map-4H M52 nominal 13.2431 m. HF-always compute p95 131.482 ms / 2 deadline, ack-then-HF 260.345 ms / 15 deadlines. No consistent coverage improvement; most candidates rejected geometry. Timing is runner-dependent, not a controlled speed claim. D03 previous Map-4H yielded 25 actually admitted factors; not promoted. Prior results are nominal diagnostic comparisons, not independent truth.

D07 MAG4D query `circle_day_fwd_rev_02`, map `circle_day_fwd_rev_06`: 8222 source scans, 8221 sent, 164451 IMU, 8214 native poses, span 821.301 s. Previous GNSS prefix fit (164 samples) horizontal RMS 19.038 m, holdout (658) 72.827 m, vertical 19.439 m. Standalone fixes only, no GNSS-map registration.

## Parallel matrix and gates

- D04 adaptive: frozen native tape and M52 map, 1x reliable ROS runtime, same guard/anchor/core/adapter and ack-then-HF feedback. A fresh actual prior graph submit (or initial 3 s grace) allows attempts; otherwise one probe per 5 s source time. Record every scheduled skip, actual receipt/hash and chronological causal decision. Compare actual attempts, factors, outage, nominal score to same H tape. This is a compute reduction experiment; do not equate fewer attempts to improved recovery.
- D04 controlled blackout: deliberately suppress only matcher work 20–50 s relative to bootstrap; retain every original IMU/LIO/native scan callback and source epoch, unchanged HF and guard. Record actual factors before/during/after and recovery latency. Reentry is an observed criterion, not assumed, and not evidence of natural long outage recovery. Both live jobs run concurrently then independent exact pair scoring.
- D07 native: source-lock the same historical MAG4D reader and normalization as Map-4I; archive normalized IMU CDR and exact native low LIO callback epoch, pose, dispatch bag-time watermark and steady receipt. The native runner can be slower than source time, so using elapsed monotonic wall time as the source delivery time would make a misleading tape. The subsequent H-only job uses actual dispatch watermark (not interpolated ghost IMU or future reference), preserves header epoch, rejects late/ambiguous/terminal data, and gates selected LIO >=95%. Physical clock and native actual IMU callback coverage are not certified by a publisher archive; the HF callback coverage is independently measured. This is not direct native-body qualification and does not qualify D07 map factors.
- D07 H: actual same frozen HF runtime, only IMU and LIO endpoints; exact callbacks/poses, positive actual LIO factors, zero GNSS/map factors, pending count zero, source association gate and full duration continuity. SI input from candidate 9.80665 scale is not scaled twice. Startup gravity/axes/calibration/clock still not certified. Only H waits for D07 native.
- D07 offline coordinates: independent archived Map-4I exact ZIP digest and extracted member locks; no reference in any runtime. Compare direct candidate UTM 52N, same 20% prefix/80% holdout SE(2), LIO-vs-reference/GNSS, and fixed timestamp shift grid. No correction or transform is selected for runtime. Local result persisted: on 821 common epochs, direct horizontal RMS 44.389 m; GNSS-to-map SE(2) held-out RMS 73.084 m, LIO-to-map 0.332 m, LIO-to-GNSS 73.049 m. Fixed shifts -10 to +10 s still have large RMS (different boundary coverage); not a clock-calibration result. These findings localize inconsistency to standalone GNSS versus the two consistent trajectories but do not prove external map truth or cause. Native LIO/map reference may have correlated methods/data.

All arms remain diagnostic and fail closed for unqualified inputs. No modification to frozen HF core, R4, legacy 17 sequence reports, main or partner branch. No runtime calibration, GNSS-map transform or algorithm promotion. 
