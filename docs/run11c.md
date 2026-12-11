# Run11-C1 — Explicit alignment boundary keyframe and trusted exit

## Evidence and hypothesis

Run11-B workflow 48721387066, evidence artifact 16492463689,
SHA256 574f33ad9a2e2b299f210df32b3bfd52330b55824d766caa56b690d98451b616.
Pinned experiment parent e54fbf4892f5c523cea480a8d29bf587f147aec1.

Seq2 raw outage 112.1–573.4 s. D0/D2 created the r10→r11 displacement
key at LIO time ~112.0766s; D1/D3 had already entered Hold ~110.544s
and skipped it until ~574.551s. D0/D2 translation covariance trace
jumped ~7× at the boundary. D2 and D1 had identical accepted and
buffered GNSS measurement timestamps, but D2 XY RMSE 6.11cm vs D1
16.95cm. All C2-like variants have ~8–11cm positive nonfixed vertical
mean; alignment translation, not tilt, dominates this new offset.
Raw Fixed is not necessarily reliable: raw height jumps 1.786m in
0.1s around 111s while LIO antenna z changes ~1mm.
Do not recover vertical accuracy by admitting those anomalous fixes.

## Frozen single-sequence experiment

Same 1× real-time Seq2 bag, pinned sources, gravity, B4 tilt-walk,
extrinsics, initialization, GNSS gate/noise, keyframe walk, lag,
and old metrics as Run11-B. Same-batch references are necessary
because the new HF header and logging require a rebuild and callbacks
can vary even with identical LIO hashes.

| ID | GNSS | Hold entry | Hold exit | Forced boundary |
|---|---|---|---|---|
| R0 | baseline | raw eligible | raw eligible | no |
| E0 | C2 Recovery Manager | trusted clock | trusted clock | no |
| R2 | C2 Recovery Manager | raw eligible | raw eligible | no |
| E1 | C2 Recovery Manager | trusted clock | trusted clock | once per entry |
| E2 | C2 Recovery Manager | raw eligible | trusted clock | no |

R0/E0/R2 are same-batch reproductions of D0/D1/D2. E2 is a diagnostic
ablation only; it can delay entry during incorrect Fixed observations.
Do not promote it. E1 isolates a causal, explicit one-shot graph
transition at the first LIO observation of the Hold rising edge.
The existing 0.5s Hold clock is unchanged; no named timestamps or GT
enter the estimator. While held, ordinary period-driven keyframe
creation is suppressed. The same old-key belief, recentering,
Random Walk between factor and noise are used for creating the
explicit key. No duplicate historical GNSS factors, hard prior,
GT-derived z offset or extra tilt/height constraint. The source
guards against creating a second variable on the same timestamp
or recreating an already-first key. Exit behavior of E1 is unchanged
from E0: resume ordinary age-based scheduling, not force a second key.
A request skipped by HF is detectable as an integrity failure, not
silently considered successful; no production retry logic in C1.

E2 selects raw-eligible clock only when not held. Once held, a new raw
Fixed alone cannot release it; age of the last trusted accepted
observation controls release. Tests cover a raw return without trust,
trusted recovery, a second outage and old clock/tape behavior.
E3 z-continuity constraints and recovery covariance decay are **deferred**
until C1 evidence establishes the effect; no tuning against survey GT.

## Evidence contract and decision

The adapter records sensor times, both clocks, submitted/trusted status,
Hold decisions and one-shot request; HF logs actual displacement-key
construction after key/relative-factor creation with old/new ID, frame,
keyframe age, force/Hold flags, old-active flag and relative center shift.
Integrity: all five complete, same LIO SHA/checkpoint IDs/raw RTK gaps,
>=98% scan coverage, >=99% baseline duration, matching clock
decisions, exact requested→actual forced events, unique new key IDs, no
periodic rekey while Hold, count match against factor logs. Record
GNSS accepted-set changes and state associations for common measurements,
per-point errors/mean Z, recovery 2/20s and correction/global/local steps.
No historical tape in either candidate. R0/E0/R2 also must match B
LIO hash and stay within 2cm on 3D, Z RMSE and nonfixed mean Z to claim
repeatability. Repeatability is distinct from structural integrity.

Performance: preserve Run10 3D/Z/Fixed/Nonfixed-Z noninferiority,
factor coverage, correction, rotation, local continuity and per-gap
recovery gates against same-batch R0. Separate desired XY goal:
E1 no worse than R2 by more than max(2cm,5%). E1 eligible only for
cross-sequence testing if all integrity, repeatability, original gates
and XY goal pass. Otherwise assess why and consider E3 separately;
workflow success itself certifies data integrity, not promotion.
No changes to main/default parameter configuration. No city or
unseen-sequence test until the C1 results are reviewed.
