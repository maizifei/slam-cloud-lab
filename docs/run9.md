# Run 9: backend combination and cross-sequence regression
Run 9 keeps the pinned HF/Super-LIO source, adapter, original frontend gravity state, motion-heading initialization, extrinsics, and default configuration unchanged. All runs use causal online output, absolute checkpoint errors (not posthoc SE(3) fit) as primary metrics, and the same converted bag per sequence.

| ID | runtime variant | intervention |
|---|---|---|
| B0 | baseline | original HF |
| B1 | tilt_walk | alignment roll/pitch random walk 0.0001 |
| B2 | single_alignment_time_gate | effectively single alignment + 30 ms factor delay |
| B3 | hold | hold creation of alignment keyframes during loss of accepted fixed GNSS |
| B4 | tilt_hold | B1 + B3 |
| B5 | tilt_hold_time_gate | B4 + 30 ms factor delay |

Run both sequences at 8x with B0 repeated independently. Screen on Construction Hall Seq2 only: same front-end output hash, same complete checkpoint IDs, replay coverage, >=5% absolute 3D and Z RMSE reductions, no material fixed-checkpoint or nonfixed-Z regression, and no material worsening of trajectory or global-correction steps. Select lowest absolute Z RMSE then lowest absolute 3D RMSE among eligible candidates. Transfer the selected config unchanged; if none qualifies, transfer B1 as a reference, not an accepted candidate. At 1x run B0 and transferred configuration on both sequences, plus B1 in Seq2 if distinct. Stadtgarten 8x screening is exploratory and cannot replace the transferred candidate. Report eligibility for review only; never change default parameters.

Every case preserves trajectories, factor counts/events, alignment states, causal checkpoint errors, all >=5s RTK nonfixed intervals, their corresponding checkpoint errors and alignment tilt/vertical decomposition, and 2s post-recovery step maxima. These steps are raw observed displacements; world-to-odom steps are correction proxies, not independent ground truth. RTK quality comes from the official sidecar, not merely indoor/outdoor labels. The same RTK sidecar is used for accepted fixed measurements and offline phase classification; surveyed checkpoint coordinates are never used during fusion.

Stadtgarten Seq1 raw file SHA256: 6f674fff7182e54d2aa12cac36b0be36d022f67e8624b3df4d1acf8018fa6e5b (official dataset pointer). No archive larger than 1 GiB is added for this sequence in the shared cache. Existing native, ROS and Seq2 cache fingerprints are unchanged. Initial IMU/stamp validation remains mandatory. Any failed case is recorded; final workflow failure is distinct from a statistically valid run whose candidate fails a quality gate.
