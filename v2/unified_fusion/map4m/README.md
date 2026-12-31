# Map-4M — D07 independent factor accounting, full-tape repeat, map representation ablation

Parent: Map-4L `d27676cd7e4fc6673c77e70651683ae8f1b02cf4`, Actions run 52866363852.
This is additive research. No backend/runtime binary, R4 or prior 17-sequence
baseline changes. No graph, map match, innovation, time association or deadline
threshold change. No formal accuracy or promotion.

## Map-4L closeout (actual artifacts and local independent verification)

Seven jobs succeeded, warmup H and live M failed their original strict audit
gates, and dependent pair was skipped. All three 1x runtime replays finished
normally. Preserve original strict audit failures and original artifact hashes.

* Full H: 164451 IMU, 8214 LIO received, 8212 attempted/buffered, zero association
  rejection, two pre-graph unattempted, 8092 update receipts, span 821.200 s,
  max output gap 50.851 ms. Both absolute sources absent.
* Warmup H: 8202 LIO received, 8201 attempted, 8200 buffered, one pre-first-state
  association reject at 1772094212085239887 ns (55.449 ms, unchanged 25 ms gate).
* Warmup M: **same source packets, delivery, decoded callbacks and exact buffered
  LIO source-epoch set** as warmup H. 8200 LIO factors, same single pre-first-state
  LIO association rejection (49.638 ms). 192/192 producer outputs were actually
  buffered as MapAbsolute with zero GNSS. 8082 graph update receipts, 8080
  optimized states, 820.051 s span, max output gap 50.851 ms, map association
  max 10.549 ms. Map innovation p95 0.151 m; producer compute p95 57.97 ms,
  source age p95 225.74 ms. Causal seed audit: 496 HF-based, 231 ack-based;
  reconstruct each seed from actual prior output/ack and LIO.
* Independent post hoc mechanism audit explicitly accounts for every pre-state
  omission/rejection and every admitted factor, keeps the original strict gate
  false, checks reliable endpoint receipts, exact callbacks, map anchor, innovation,
  covariance, source ages, graph factor association clocks and causal seed
  provenance. This is **not** a rerun of the failed strict workflow or proof that
  fixed two-second warmup solves initialization. The graph starts later when LIO
  is delayed; first-state times vary with runner callback scheduling. Retain
  full input rather than changing the prefix again. No timestamp manipulation.
* Reference-free H/M relative trajectory difference after common anchor: RMS
  1.893 m, max 2.238 m; this is an estimator-to-estimator difference, not an error
  against truth. 14,568 interpolated H output epochs in common covered duration.
* Map matching remains weak: fixed-anchor shadow 142/727 (19.53%), max inclusive
  outage 521.0 s; live 192/727 (26.41%), max inclusive/tail outage 159.33 s,
  does not pass frozen 75% coverage screen. Live vs shadow not the same seed.
* Oracle 84 epochs each: 33/84 IMU-frame and 31/84 LiDAR-frame hypotheses passed.
  Inside-bbox near distance fraction medians ~99.4%, planar support ~37–38%.
  Three outside-bbox probes failed rank. Therefore dense-map surface normal
  representation/support, not just distance overlap or initialization, requires
  investigation. Exact two-process CDR probe 129/129 semantic and byte match;
  historical mismatch cause remains unproven, while the newly persisted source
  tape is byte-verified.

Local execution of `mechanism.py historical` on the digest-verified shared tape and three replay artifacts
succeeded. Aggregate receipts are in local-{H-full,M,pair}-report.json.
The current audit separates a diagnostic mechanism result from the unchanged
strict gate, which remains required for future formal benchmark admission.

## Map-4M workflow

Four independent jobs start without waiting:
1. Reproduce independent historical audit with immutable ZIP metadata/tree locks
   and actual shared SQLite tape verification.
2. Full-input H repeat at 1x. No reference, map, GNSS, anchor or warmup removal.
3. Full-input M replay at 1x. Reuse identical full IMU/LIO CDR, known diagnostic
   anchor and exact native body scans, unchanged Map-4K live producer and frozen
   HF binary. No recorded map poses or reference trajectory. Preserve explicit
   strict outcome, graph accounting and coverage status.
4. Map-only representation generation: exact same source PLY, unchanged local
   origin and original sampling scheme; reproduce existing v10 PCD hash first,
   then build 0.05 m/unsampled raw variants. No query sensors or poses downloaded.
5. Once H/M complete, independent same-source paired audit (differences allowed
   only for pre-first-state accounted LIO factors; strict result separate).
6. Once map assets complete, oracle x2 and fixed causal seed shadow x2 run in
   parallel. Oracle uses same 84 fixed epochs and nominal frame hypotheses for
   comparing representation support; it exports no measurement poses. Shadow
   replays same 727 actual M seeds/body bytes without access to reference or
   live feedback, so isolates representation changes. Remains nonadmitting.
7. Summarize both candidate types; prioritize further diagnostic replay only if
   both oracle hypotheses and actual causal-seed coverage improve, retain >=90%
   original accepted observations, and shared accepted poses meet position/angle
   agreement. This is not an accuracy claim nor promotion.

Limits: single privileged one-time reference prior selected after exploration,
nominal IMU g-to-SI 9.80665 and physical calibration/pose-frame/CRS/covariance
not fully qualified. All formal accuracy, independent global initialization, GNSS
and multi-dataset promotions remain blocked. No oracle pose is supplied to HF.
