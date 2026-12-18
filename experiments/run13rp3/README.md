# Run13-RP3: one bounded recovery-weight intervention
RP2 (50297367483) all 8 exact transport/association/reference gates passed.
Campus06 C00/C01/C11 3D .875934/.882245/1.075721, Z .170208/.170964/.648170m.
Campus07 1.817598/1.689282/1.625636, peak antenna step 1.364605/.449637/.421632m.
C11 fails the frozen conditional non-regression gate on Campus06; C01 is a
conservative working candidate, not an RP1 screening winner or product baseline.
No universal tight tilt; retain C00 and opt-in options. Campus references are
conditional GNSS/INS and are not independent truth.

Mechanism: Campus07 178s natural inter-fix gap (363.75–541.75s relative time).
C01 first accepted return +4s, residual 1.467923m, NIS .833976 (inflated
prediction covariance), measurement sigmas .09/.09/.18m, adjacent antenna
step .449637m, local .077672m max in return window. Alternating soft and
normal recovered rows at +5..8s; no direct false-fix conclusion. C01 gap
entry-relative RMS 2.824m / pre-return 2.377m; C00 2.775/2.018m.
Recovery weighting cannot repair historical outage errors. Campus06 199s
gap has isolated valid epochs +2,+3,+7s with no accepted return within
window; do not relax availability or claim a small step is recovery success.
This is a separate diagnostic, not tuned here.

P00: exact C01 walk [.005,.005,.001,.03,.03,.05] and all historical settings,
new flag explicitly false. P01: only adapter.recovery_residual_floor=true.
For accepted recovered/ramp rows, sigma=max(raw_sigma*scale, norm(residual)/3),
elementwise. Same residual floor already used for soft_recovery; normal
innovation, rejected rows, thresholds, covariance prediction, Hold entry/exit
and GNSS admission logic unchanged directly. Future state/gating can change
indirectly. This is a causal experiment, not a hard step cap nor guaranteed
convergence. Default behavior remains unchanged. Native self-test covers
off, recovered, ramp, soft, normal, reject and small residual.

RP3-A: Campus06/Campus07 native 1Hz, max-parallel 2. RP3-B: Stadtgarten Seq1
native 10Hz, one runner. Separate ABI fingerprinted warms (1Hz and 10Hz),
same native cache, new ROS builds if exact miss; original transport preflight
runs actual P00/P01 configuration on four isolated domains before raw
download. Two conditions per sequence, data fetched once; retain 12GiB disk
reserve, persistent source/expected header timestamp parity against RP1-R/RP2,
same source conversion+reference, valid native transport, association,
same front end, prior C01 parameter/datum parity. No baseline retuning.
Audit actual applied sigmas for every quality row vs raw logged sigma, reason,
scale and residual, count activations; compare historical repeatability then
test accuracy/continuity. Predeclared provisional guard: repeat P00 prior
C01 3D/Z RMSE <=3cm difference and peak step/correction <=5cm difference.
Candidate nonregression 3D/Z/peak <=max(5cm,10% control); actual accepted,
trusted and Hold return not delayed by >2s (1Hz), accepted/trusted by >0.5s
(10Hz), never submit inside Campus natural gaps. Guard 10s post-return Campus
conditional RMSE and RTK-SLAM control-point gap RMSE; no pooled metrics and
no promotion. Meaningful peak reduction >=max(5cm,20% control), mechanism
activation on target Campus07/SG1. Results with failed control repeatability
remain diagnostic only. No retries due to unfavorable scores. Review both
jobs before any decision; if no strong gain, freeze C01 with limitation and
separate outage drift/reference/observability diagnosis from recovery.
