# Run13-RP1-R — transport startup repair, frozen experiment

RP1 (Actions run 50263814248) warmed both caches and prepared all three sequences, but
all 12 cases exited before the bag player was launched. The pre-player one-shot
ROS CLI probe saw only /parameter_events and /rosout and returned Unknown topic
/livox/imu. No native receipt or accuracy evidence exists for those cases.

The runner patch removes that premature CLI probe; it preserves the R2R2
paused reliable player, exact endpoint checks, four-second stable graph and
service-confirmed resume, callback stamp traces, and graceful shutdown.
Neither estimator code nor any estimator parameter is changed.

Before large data download, the warm job executes the actual cached binaries
and native bag player, using a 5-second synthetic transport fixture (1000 IMU,
50 empty LiDAR, 10 invalid GNSS messages) in the four isolated domains.
All exact callback and startup gates must pass. This is not trajectory accuracy
evidence; the guarded fixture flag only suppresses output trajectory validation
for the explicitly marked fixture, never for real data.

The original three independent sequence jobs (max-parallel 3, fail-fast false)
remain intact; each uses the same four parameter variants in sequence. Original
source manifests, message counts, and expected header timestamp hashes must
match RP1. The real converted bags are regenerated (original runs deleted
them); matching CDR bytes across runs is not assumed. Each per-sequence job
stops early on shared startup failure, retaining logs. Full native receipts,
parameter contracts, metrics, and original factorial decision gates remain
mandatory. No tuning or further branch selection is justified by a transport
failure.
