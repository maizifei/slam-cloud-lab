# Run13-E2D-C: cross-scene check on MSN-DE Campus06

## B gate and negative result
E2D-B run 50193401957, commit 0cdece85111f3831df9ad3deea695966ac6caaba,
artifact 17185952416. Independently downloaded SHA256
78d0e1204efcc796a1f2d6c6044bff797792a540e00e60e71977a8da758d5fa9, 214 files.
All gates pass, including exact four-way LIO hash and historical SG2 hash,
175191 HF/LIO IMU receipts, 8643 LiDAR, 3541 GNSS receipts, 43745 state keys,
8623 LIO and 3139 GNSS buffered, no rejects, max association 10.477543/9.701967 ms,
36 real walk edges each; D20/D30 36 matched axes each, covariance reconstruction
max 5.42e-20, whitened squared residual max deviation 1.12e-16. Same 4 Hold/3 Recovery.

| SG2 case | 3D control RMSE m | XY m | Z m | max world step m | max correction m |
|---|---:|---:|---:|---:|---:|
| D00 | .849470 | .789776 | .312816 | 1.497418 | 1.545472 |
| D10 | .827566 | .779724 | .277299 | 1.458183 | 1.506485 |
| D20 | .849160 | .789430 | .312846 | 1.496441 | 1.544571 |
| D30 | .838227 | .790787 | .277994 | 1.505221 | 1.553463 |

D00/C00 historical 3D +0.29mm and max world step +0.73mm; D10/C10
+0.12mm and +0.15mm. D20 vs D00 practically unchanged. D30 vs D10:
3D +10.66mm, XY +11.06mm, Z +0.69mm, max world step +47.04mm.
D30 physically decouples gravity and yaw (nominal inclination max .7634 deg,
nominal local-over-gravity heading cost ratio max 2.775) but no precision gain.
D10 vs D00 reduces Z RMSE 35.52mm; D30 vs D20 reduces 34.85mm; SG2
191.9s gap Z RMSE .2295/.1246/.2295/.1261m; worst recovery remains near 608.63s.
C11 historical tighter yaw achieved .494762m 3D and .183738m max step,
not a controlled same-yaw E2D-B comparison. Do not promote gravity model.
Estimated reference attitude is not attitude truth. No causal claim that
new yaw freedom alone explains degradation; priors, Hold and GNSS are unchanged.

## C pre-registered same matrix, unchanged estimator model
D00 local/default tilt, D10 local/tight, D20 gravity/default, D30 gravity/tight;
sigma tilt .005/.0001 rad, heading .01 rad, translation .03/.03/.05 m.
Same as B. Native 1 Hz rate adapter (as historical Campus), 50Hz/80ms/25ms;
same 629s Campus06 full sequence; no new parameter search. 1x replay,
same R2-R2 strict pause/reliable receive mechanism as B. Independent of SG2
but used in earlier development, NOT held-out. Build source pins and gravity
patch identical; explicit 1 Hz patch and patched adapter included in cache key.

## Evidence gates
Historical successful Campus E2C run 49731602525 artifact 16970754351, independently
downloaded SHA256 6794e490a813a7a29dad4ada5f10903baefabe0580d62730bc7b0da90707839a.
Logical input SHA256 082ccc26cc771ab7d3c28e42d23b1ed8026b7bfca30a018ddc47126d28ec0a9c,
full input audits match E2B-R and E2C. Counts 125822 IMU, 6291 LiDAR, 373 GNSS;
verify exact ordered header receipt stamps for both IMU consumers, LiDAR and GNSS.
Stable 4s named endpoint readiness before resume, unchanged 25ms association gate,
no rejects, full coverage same source and reference contract, byte-identical paired
LIO trajectory hashes. Historical LIO hash 71693dc111e23131a54ae4945b7446af91bb36718fb5bc599a59e72e9a93796c.
Compare historical local C00/C10 exact parameter parity and 35 edge/lifecycle key
pairs, >=98% historical paired LIO overlap <=2cm RMSE, conditional reference
RMSE deltas <=2cm and max antenna world step delta <=5cm, identical reference
epochs/coordinates, common 582 reference/326 fixed epochs. Old Campus lacked
exact receipts; if regression guard fails preserve evidence and investigate
rather than relax thresholds. New gravity variants may legitimately have changed
lifecycle; report, not hide. Every actual covariance row checked against axis,
eigenvalues, actual white residual. All failures prevent promotion.

Reference is conditional ENU antenna convention (verified via RTK-only shift,
0.419089m GNSS/reference holdout RMSE), NOT independent truth; no fitting to HF.
Historical C00/C10: 3D .876617/1.063206m, XY .859845/.842029m, Z .170660/.649148m,
max antenna world step .204994/.183366m. Tight tilt appears harmful here in Z;
test whether physical gravity geometry changes that response. Evaluate same
conditional reference, fixed subset, matched gap/recovery metrics, local step,
GNSS quality and estimated attitude. Interpret alongside SG2, no pooling across
different reference semantics. If no cross-scene benefit, retain experimental
model without default promotion; prioritize independent yaw observation and
gravity initialization/observability tests; independent holdout before promotion.

Local preparation/compile syntax, shell/YAML and numeric/receipt self-tests,
historical fixture for four-way conditional scoring, quality, reference attitude
and actual covariance parser/regression all pass. Fixture used historic real
edge logs + synthetic covariance/axis rows, not real C outcomes.
