# Map-4-A1 admission (not HF performance)
Source artifacts locked from the user's independent prior-map benchmark:
E05 consumer map, E5-A full sensor catalog, E5-D1 native complete Super-LIO
and causal receipt. Consumer archive may contain blinded query files; tree
verification checks bytes but geometry selection only reads map.pcd. Catalog
contains metadata about reference; no reference or seed pose is consumed.
Two datasets run independently, original map points and coordinates unchanged.

Transfer the two fixed Construction budget ratios 108106/416818 and
216842/416818, rounded to integer original records. Retain same quotas per
occupied 1m voxel in balanced and normal-priority variants. Map-only K12/K6
thresholds unchanged; chunking limits temporary PCA memory, not neighborhoods.
Report geometry support and nearest original source point distances only,
never represent these as localization precision. Store exact generated PCDs
and SHA256 for future native replay, no automatic selection/promotion.

Independent causal interface audit rechecks original catalog and strict native
high-rate tape, each query's freshest source/receive-causal sample <=100 ms,
all source gaps and missing observations. D03 2029/2029, D04 5112/5119 in
local qualification. Child frame empty, nominal extrinsic, raw IMU units,
no deskewed cloud or independent map-frame anchor admitted. D04 real IMU gaps
remain untouched; no GNSS in source catalog. No HF process/graph factor or
accuracy score is claimed by this step. Do not use reference-derived previous
seed as a formally independent map anchor. Before actual HF replay, verify
sensor/pose frame, unit/extrinsic and sensor time contracts, causal deskew
and independent startup binding.
