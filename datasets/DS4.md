# DS-4 data preparation and asset contract

## DS-4-A closeout (run 52750319649)
RTK Construction2 and MSN campus07 completed full acquire, normalize and verify. Split aggregate audit was not executed because i2Nav Building00 failed. Cache and previous artifact unavailable; cold download and conversion finished, exact counts 12442 LiDAR, 248858 IMU, 1244+1244 GNSS. Failure at frozen contract.json hash; frozen GNSS lever y 0.04760132334388849 vs observed 0.047601323343888495 (one binary64 ULP). Bag hash checked before contract; truth locks not yet checked. No payload acceptance based on counts alone.
DS-4-A-R1: first check every generated hash, independently require original bag and both truth SHA256, require all contract fields exactly equal except the observed one-ULP field; restore exact frozen contract bytes only after checks. Preserve original contract and hash evidence. Do not alter any legacy data recipe, contract key or frozen result. If truth differs, fail closed and retain evidence. Prior successful cases audited independently using same-run review/compact receipts.

## DS-4-B candidate routes
FPV2 legged_transition00: exact C6 snapshot, cold archive + native bag hashes, full LIO conversion, compare ordered semantic hashes and counts to D2B-R2 receipt; sensor-only, no reference or GNSS. MAG4D library_day_fwd_03: exact M8 snapshot, locked ROS2 bag + pose acquisition, common candidate Bundle/CAS and access isolation. Neither is generic execution or formal accuracy approval; no estimator compiled.

## DS-4-C asset bundle v1
Map/query/calibration are consumer roles; reference and association are evaluator-only. Candidate manifest has immutable asset SHA256 and size, query and map sessions, independently tracked frame and independence status; same-session independent rejected. `asset_contract.py` verifies logical view and file contents; does not implement OS sandbox. D07 candidate map from circle06, query circle02, reference poses query02; full-query previous receipt from E05-R4, no new full query download in map-only check. Frame and reference independence unverified. GLoc additional gravity/opaque query assets need later versioned extension.

## DS-5-A
Consumer migration starts with explicit read-only role projection. Existing native/runtime/benchmark requests remain unchanged until each route has real payload and isolation proof. Do not confuse prior-map consumer map with evaluator truth. A candidate receipt is not authorization, score, or durable data storage.
