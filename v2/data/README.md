# P1-06 data layer contract

Independently prepare a registered sequence, without the fusion algorithm or
its YAML configuration. This is the first data-only stage, not a claim of
end-to-end v2 consumer integration.

## Interfaces

- Registry: catalog.json stores provider, source lock, frozen format-normalizer
  snapshot, capabilities through observation roles, calibration convention,
  sequence-specific expected counts, and reference scope. The provider type and
  normalizer type are independent selectors.
- CLI: cli.py plan / acquire / recover-check / normalize / verify. plan rejects
  duplicate, unknown or unsupported cases before downloading. Each case's
  contract key includes registry spec, data code and relevant frozen source
  inventory locks. The key does not include estimator code or tuning.
- Providers: Hugging Face (version + SHA256), Kaggle split ZIP (current directory
  lock + CRC/sidecar verification), OneDrive rclone (manifest lock + size).
  Provider stage hands off raw data and source receipt. No secret is needed in
  normalization or verification. Existing i2Nav normalized/reduced data may be
  recovered only after checking locked hashes.
- Normalizers: preserve prior sensor semantics and verified decoders. RTK
  builds only the Livox ROS2 message wire interface. MSN records the physical
  calibration and detected PC2/custom-message format without editing algorithm
  YAML. i2Nav verifies the previous normalized payload or rebuilds it using the
  frozen converter. Existing snapshot is pinned and checked on every runner.
- Output directory: bundle/sensors contains only ROS2 sensor topics; bundle/
  reference contains evaluation data, never an observation topic. calibration.json
  contains sensor calibration (not a tuned fusion configuration); conversion.json
  and source-receipt.json retain audits. bundle-manifest.json records the role
  map, observation semantics, exact SQLite counts, reference scope and every
  payload member SHA256. The verifier checks all members, exact bag topics and
  types/counts. No canonical renamed topic is forced on a legacy adapter.
- A consumer must receive only sensors and calibration, and choose its own
  algorithm profile. Evaluation separately receives reference. P1-06-B will
  enforce this at process/runner boundaries and run parity tests. The current
  separate directories do not by themselves sandbox an arbitrary consumer.

## Adding a sequence or a provider

For a registered compatible sequence change only the request, not the workflow
or algorithm. New compatible sequences require a locked source, validated counts
and semantic/calibration record; extend the registry, not the estimator.
Provider plugins implement acquire(spec); format plugins return the normalized
sensor bag, reference, calibration, observation semantics and counts.
Kaggle is currently locked to the Campus split archive; generic arbitrary
Kaggle archives and new OneDrive scene time/calibration conversion are not yet
qualified. Adding a new source format requires its own adapter and real tests.

## Acceptance

V2-P1-06-A runs three full data-only paths in parallel; RTK and MSN cold,
i2Nav recover preferred with validated reduced/raw fallback. A failed or missing
provider/normalizer input cannot be declared compatible. Check the compact
manifest and source receipt in the evidence ledger; normalized sensor data and
truth remain on the runner (existing i2Nav workflow-only cache/recovery source).
No new large cache is uploaded by A to avoid evicting existing runtime caches.
Storage policy and integration into the real runner are B's remaining work.
i2Nav data is upstream academic-use only: https://github.com/i2Nav-WHU/i2Nav-Robot
(pinned upstream license/revision in existing data provenance). Do not redistribute.
No secret or raw measurement/reference content is committed to Git.

Local test: python3 -m unittest discover -s v2/data -p 'test_*.py' -v.

### Failure and retry
A-R uses retry.json and the same reusable data workflow. Campus07 raw file hashes
are now explicitly locked from the successful A acquisition. The preflight
checks both actual pinned MSN decoder sources (CustomMsg and PC2), including
undefined global names and execution of the two calibration-summary expressions.
This protects against the A-run stale base['frames'] NameError. No estimator
configuration is introduced, and the real conversion remains a required gate.


## Planned provider/normalizer extension: FusionPortableV2

See [FPV2 onboarding and qualification](fpv2-onboarding.md) (V2-06-C).
The user reports configuring Google Drive rclone credentials in Actions Secrets.
Authenticated acquisition, full archive integrity, per-sequence sensor/reference semantics,
normalization and runtime qualification remain separate gates. The plan is not an
executable registry entry. No existing provider, sequence, or algorithm changes are implied.

### Candidate plugin path (C3-A)
`plugins/gdrive.py` is a source-only, explicit path + size/MD5/SHA-locked
provider, independent of ROS and algorithms. `fpv2/normalize_candidate.py`
registers its candidate normalizer only in the qualification process, reusing
existing bundle checks and runner-local publish/restore; no executable catalog
entry or legacy contract key changes. Its selective fingerprint records explicit
decoder/provider dependencies. The candidate view contains raw LiDAR and three
raw IMU streams only. GNSS, prior-map and reference-frame qualification remain
separate gates; ROS1 Header.seq is not carried to ROS2. No raw files or reference
are published as evidence.
