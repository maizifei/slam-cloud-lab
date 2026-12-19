# Access-07-C-R — recover erased dataset cache and run short HF baseline

## Failure evidence

Run 50486695593, jobs 155780179608/155780179853 both failed at the first cache restore with `fail-on-cache-miss:true`. Neither data audit, HF build nor fusion ran. The reason for cache eviction/unavailability is not observable from the runner logs. No fusion parameter changes are justified.

## Repair

Prepare runs once, and supplies the two independent audit/fusion jobs:

1. Restore fingerprinted short cache; if missing, try matching unexpired prior same-repository main-branch artifact; verify content SHA256 and metadata.
2. If short bundle missing, try the exact D1 normalized full cache, then the verified reduced ROS1 cache.
3. If both large caches miss, authenticate to the previously verified OneDrive share using the existing repository Secret; verify the same manifest fingerprint, then download and reduce the original bag with the already validated 06-A recipe. Normalize with the exact original D1 converter. On normalized cache miss, attempt to save the full dataset again for future full runs, but cache saving is not a prerequisite for the current run.
4. Slice normalized CDR payloads without alteration to 125 seconds of all four topics; retain a separate full GNSS-only bag for the C1 audit. Preserve D1 truth/extrinsic contract and original timestamps. Publish the compact bundle as an Actions artifact scoped to this workflow; include provenance and upstream license; verify file digests on every consumer. Use short cache as a fallback if artifact transfer fails. Artifact retention is 14 days, not permanent storage.
5. C1/C2 run in parallel after preparation. C1 audits both full GNSS streams from the dedicated GNSS-only bag. C2 is the same 120-second HF recipe, still OEM7 only, no truth initialization. The one-Hz adapter and HF settings are unchanged.

If original source or authorization changed, the source preflight fails explicitly instead of silently using a different dataset. Full source recovery may take ~33 minutes (06-A historical run) plus normalization and build. The first job may restore a prior layer and avoid that cost; check actual cache/manifest/download steps. All scripts and workflow shell blocks were syntax-checked before push; slice, artifact transport and fusion are runtime-verified in Actions.

The dataset is intended for academic benchmarking according to its upstream README. No OAuth token or private configuration is included in the bundle.
