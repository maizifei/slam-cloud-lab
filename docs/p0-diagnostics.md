# P0 / P1 diagnostic and candidate regression, Construction Hall Seq. 2

Reference: run #5 (48505426538), code ea35d08, original parameters unchanged. 
The baseline on the 1x/3x/8x replay was 0.5003/0.5701/0.5271 m absolute control-point RMSE.
The three original LIO trajectories have identical byte hashes. RTK is non-fixed from 112.1 to 573.4 s, relative to first RTK timestamp. The original 8x run had four time-association rejects. GNSS recovery produced approximately 1--1.3 m world-frame corrections in a 50 ms output interval.

## Hypotheses and isolation

The HF implementation creates centered reference-frame alignment keys every 10 s and applies the supplied random-walk standard deviations **per key transition**. GraphManager exports the optimized, *decentered* transform T_hf_world_lio_world. It leaves the returned covariance in the original keyframe convention. Record that actual transform alongside the exact optimized-state timestamp, rather than treating the centered initial guess in the text log as an estimate or inferring reference-frame state directly from robot pose differences.
Inspect the vertical components of R(t)p_L + t(t) relative to the last available pre-outage transform, and the optimized-pose residual to that mapped LIO measurement. These are decomposition diagnostics, not ground-truth error over the continuous trajectory. Log bias, covariance diagonals and propagation/report lag, plus HF continuous odom and world-to-odom outputs at 20 Hz.
The version-pinned core instrumentation changes logging only: association rejection, actual buffered expression, buffer rejection and signed timestamp difference. 'Buffered' is not proof of optimizer consumption. This instrumentation can perturb scheduling, so replicate the instrumented baseline. No change to sensor weights, GNSS quality gates or the original absolute-pose coupling.

## Screening variants

- baseline: original config, logging only.
- tilt_walk: only x/y reference alignment rotation random-walk sigmas reduced from 0.005 to 0.0001 rad/key.
- rigid_walk: all six walk sigmas reduced (0.0001, 0.0001, 0.0002 rad; 0.001, 0.001, 0.002 m per key).
- single_alignment: retain a single alignment key for this 600 s sequence by making keyframe interval 10,000s. It remains an optimized variable, not a frozen transform.
- time_gate: baseline graph configuration, defer LIO and GNSS submission until at least 30 ms of subsequent sensor-time IMU data is available; diagnostics record actual match time. Initial graph bootstrapping is unchanged. Not a deterministic-scheduling guarantee.

Screen at 8x, with two baseline repetitions. Select at most one candidate for held-rate regression, not for automatic production promotion. Candidate has to match all 16 survey checkpoints, retain LIO and global trajectory coverage, improve absolute and SE(3)-aligned checkpoint RMSE by at least 10% vs repeated-baseline mean, improve indoor RMSE, maintain outdoor RMSE <= 0.05m, world max step <= baseline max+0.05m and not increase the combined rejection count. Reproduce baseline 1x and 3x; run eligible candidate at 1x and 3x with same checks. Require cross-rate trajectory RMS differences no worse than the baseline by >0.02m. These are experiment-screening criteria defined before the new runs, not product requirements. An eligible candidate still needs independent-dataset validation and code review. Do not edit default YAML weights or deploy automatically.

## Evidence

Each case: original TUM files, exact optimized state/transform streams, causal heading alignment, factor events.csv, decomposition.csv, diagnostic metrics, official checkpoint metrics, logs, resolved parameters and wall time. `evidence/p0/screening.json` and `comparison.json` summarize gates. Dataset truth is 16 discrete checkpoints; no dense true pose exists. Repeated/multi-rate consistency is not absolute accuracy.
