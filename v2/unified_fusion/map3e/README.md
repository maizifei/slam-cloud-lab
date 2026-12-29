# Map-3-E: point density vs spatial coverage, causal output diagnostic

Map-3-D (run 52588499373): all nine jobs passed evaluation integrity.
Watchdog-full attempted 467/562 registrations, 452 graph MapAbsolute factors
(437 in the fixed-GNSS gap), same-map position difference 2.474 mm RMS.
Its 16.31 s longest map-factor interval compares with 85.59 / 83.55 s for
age-only / motion-only. One motion-inconsistent sample is not broad validation.
CPU times are cross-run diagnostics. Fixed-only GNSS tape cannot prove general
RTK status handling. No GNSS gate changes or promotion.

The prior 25.94% tile crop raw recovery jump was 1.296 m; archived recovery
reproduced native evidence and sparse residuals but its original map count
screen STILL failed (2 factors, zero in the fixed-GNSS gap).

## Native parallel arms (E1/E2)
All use the exact original Construction 01 map, Construction 02 sensor input,
frozen anchor, GNSS sidecar, same signed HF runtime, same matcher policy,
no scheduler or temporal availability mask. Geometry preflight never reads query.
- balanced-52: 216842 original records, equal to tiles-50 count.
- balanced-26: 108106 original records, equal to tiles-25 count.
  Both preserve all 53 occupied 20 m XY tiles and all 28670 occupied 1 m XYZ
  voxels. Nested deterministic allocation uses map record order only.
- historical-light: 272031 records, exact archived 48 10 m tiles, 16 original
  20 m tiles represented. Archive from run 51068330665 / artifact 17551381044
  is verified against Map-0 lock and per-tile exact record multiset.
  Historical selection is map-source only by manifest; GNSS retention provenance
  is not asserted. This is a static merged-light PCD, not a dynamic tile loader.
Native factors and fixed frame are checked; same independent 16 sparse control
points are scored only after graph integrity passes. No new minimum-count bypass.

## Archived output diagnostics (E3)
Independent 25% failure sample and 100% stable control. Raw HF remains untouched.
Only after the recorded map-anchor approval, propagate a separate diagnostic
pose by LIO SE(3) increments; extrapolate only the two latest source-time
samples <= HF timestamp, horizon <= 0.15 s; bound translation/rotation correction
relative to propagated pose at 0.2 m/s & 5 deg/s or 0.5 m/s & 10 deg/s.
Check prefix invariance and correction bounds; report raw/smoothed step metrics
and disagreement with raw HF (NOT truth). Archive lacks arrival-time evidence,
and the output is NOT a ROS2 control interface or an accuracy claim.
Local preflight on the actual archived 25% sample: recovery 5s max step
1.2961 m raw, 0.0882 m slow, 0.1005 m fast. At +5s slow position disagreement
0.540 m; fast 0 m; both have rotation disagreement >1.6 deg, including on stable
control. Do not promote either profile; report tradeoff/corrective lag for
future design. No replay rerun needed for these two diagnostics.

Three native arms and two offline jobs start independently; three E2 scoring jobs
each depend only on their own native replay. Frozen R4/17-sequence baseline
and existing candidate binary remain unchanged.
