# Map-5-I-R2 / Map-5-L / Map-5-M (diagnostic; frozen fusion core)

Parent run 53152379280, head 4c50f515d3884f1f9dc1ff04bdeec04ebe6037b7.

* Campus and Circle: prior I-R1 source checks passed, Reliable matched_count=1,
  but discovered subscriber name was _NODE_NAME_UNKNOWN_ (graph propagation
  delay), and the synchronous name assertion stopped capture before any LIO.
  R2 waits for stable isolated Reliable reader on each channel (named Super-LIO
  preferred; unknown is provisional only after grace). Real LIO output is
  required during replay; original full source and output coverage gates
  remain. No HF or GNSS update in frontend; no algorithm change.
* FPV2: K used no query reference. Campus/North each passed 2/3 independent
  windows, with 0.155873 m/0.129228 deg and 0.153266 m/0.159156 deg agreement.
  Parking 0/3, no continuation. The middle binding window failed both maps.
* L: lock the first unique passing window at the end of its held-out scans;
  no ground truth and no later binding estimates for state updates. Skip
  all prior training/heldout scans from primary scores and feedback; test them
  separately as diagnostic only. Compare fixed vs strict-past-feedback;
  score newly scheduled scans including association misses; provisional
  70% gate only, no HF admission or accuracy claim.
* M: use the first window's implied relative Campus/North transform only;
  evaluate direct geometric source map nearest neighbors (fixed overlap
  cohort, identity and 5 m offset control, spatial tile stratification).
  Later-window implied transform consistency is reported separately.
* Raw FPV2 queries are not deskewed; recorded LIO to raw sensor frame identity
  hypothesis and timestamp semantics remain unqualified. Maps may overlap,
  but neither map georeferencing nor an independent accuracy reference is
  certified. Do not promote factors based on this diagnostic.

All archived inputs are pinned by GitHub artifact ID, digest, original run/head,
and extracted member tree. The workflow keeps the signed archived candidate
runtime identical for native replay and reuses the original matching guard.
