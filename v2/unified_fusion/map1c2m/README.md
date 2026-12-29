# Map-1-C2-B3-M — recorded real prior-map factor: paired mechanism experiment

H-R1 succeeded (run 52424794808 / job 162169473928); full archive
18103528770 SHA-256 verified, 119819 IMU callbacks, 5867 LIO callbacks,
5864 LIO graph factors and zero GNSS or map. Exact H input CDR summary,
core and adapter configuration, CI report and trace hashes are sealed in
H_R1_CI_RECEIPT.json. No H trajectory is available to M runtime.

The candidate is a reversible delta applied to exact C1-R1 adapter source.
The shared HF core, native and frontend linked objects and LIO/GNSS policies
must remain unchanged. The prior-map mode is explicit and exclusive;
fixture mode is unchanged; map+GNSS is rejected. No default promotion.

The B1 geometry-qualified startup map pose is delivered as a dedicated
recorded anchor message with original source epoch at historical approval
time. The adapter saves a same-process bracketing HF pose at the source
epoch (translation interpolation, quaternion SLERP, <=75ms bracket),
keeps the witness through the 20.58s delay, then writes T_M_W exactly once.
It does not treat delayed approval as a current-time pose correction and
does not insert the anchor itself as a factor. No historical H pose is
read by the estimator. Actual map measurements use a separate prior-map
topic, original observation and delivery stamps, fixed HF world, and
C1's 25ms graph association, 0.5s state support, 0.75m / 0.3rad
innovation gate, Huber 3 and exact factor/receipt reconciliation.

One build yields a single candidate runtime for three parallel full
599s 1x arms: H2 (map disabled, regression vs H-R1), M025 (0.25m
position and 0.10rad rotation one-sigma), M050 (0.50m and 0.20rad).
These intentionally conservative constant independent isotropic blocks
are *experimental*, not B2's conditional covariance and not a calibrated
measurement covariance. No cross terms are discarded from a qualified
source. All sensor CDR fingerprints must equal H-R1 exactly; actual map
callbacks, bound anchor, source epoch, innovation and actual buffered HF
factor events are independently audited. H2 vs H and each arm's pre-map
world trajectory RMS tolerance 0.10m is a development regression guard;
at least 100 accepted map factors and post-map displacement >0.02m
are mechanism-coverage/effect gates, not accuracy gates.

This is replay of real historical map localization measurements against real
recorded IMU/LIO, not a simultaneous live frontend or independent absolute
accuracy benchmark. H-R1 is downloaded only after runtime exits for
audit. B4 independent truth evaluation and joint GNSS+map remain blocked
until evidence review. R4, frozen 17-sequence baseline, production config,
and HF shared core are untouched.

## B3-M-R1 retry: shared CDR, not a weaker input gate

Original run 52430924778 built successfully; three replay jobs failed
before starting because the historical H-R1 LIO per-topic CDR hash differs
from all three newly generated bags, despite identical source numeric
hashes, timestamps, source provenance, HF core/config and IMU CDR.
The three new LIO hashes were equal. Prior H raw bag was excluded from
artifacts; exact byte-level explanation cannot be established. See
B3_M_FAILURE_RECEIPT.json for verified archives and hashes.

R1 restores the existing candidate archive 18107685478 (exact metadata,
extracted tree, SHA256SUMS and runtime identity); no new C++ or runtime
build. The common job reconstructs **one physical bag** from the same
locked numeric inputs, checks every decoded ROS message (all fields,
header and delivery stamps) against independently populated expected
messages, and archives bag, exact CDR fingerprints and file hashes.
Each arm restores and verifies that exact shared bag. Map arms merge only
the two explicit map topics; IMU/LIO CDR and delivery stamps are verified
again before/after replay. The historical H-R1 comparison is a regression
check on the same numeric source, not a cross-run raw CDR identity claim.
The primary mechanism effect comparison uses same-round H2, not historical
H-R1. All original graph, anchor, innovation and covariance checks remain;
same-round pre-map consistency and material-effect checks are applied
after all three arms. No independent accuracy claim or production promotion.
