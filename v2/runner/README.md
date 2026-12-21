# Native consumer (V2-P1-06-B1)
 
Use `request.json` on main to auto-submit the two frozen native cases. The data
contract_key comes exclusively from v2/data; it is not derived from the algorithm
revision, experiment settings, build cache, or fusion variant.
 
- `native.py plan` resolves and rejects unaudited sequence/transport/profile pairs.
- Provider and decoder run in an independent frozen checkout, without algorithm
  configuration. `publish` verifies and atomically renames bundle into a private
  same-filesystem CAS; `restore` verifies the cold manifest hash and all members
  before linking sensor-only files. It makes no provider call.
- The consumer sees input-manifest, calibration and sensors only. Input hashes are
  checked before and after replay. The replay UID is unable to traverse the CAS,
  and receives no source credentials. Only a root evaluator accesses reference.
- Frozen legacy C00 (not shared Gate), 1x, two independent jobs. Build cache is
  independent from data cache. Strict timestamp/callback and association audits
  plus evaluation are required; no accuracy improvement or version promotion
  inferred from successful execution.
- Receipts, calibration, binary/source/config hashes, metrics and status go to the
  experiment ledger. Larger raw run logs/trajectories are time-limited Actions
  evidence and no full normalized bag is published.
- B1 CAS is **local to the runner lifecycle**. Cross-run storage and native i2Nav
  executor integration are separate B2 work; historical cache recovery is not a
  new generalized persistent CAS. Future profiles/map support require qualified
  sensor roles and evaluator contracts, not cloned data providers.

## B2 i2Nav adapter and recovery

[i2nav-request.json](i2nav-request.json) selects one original-speed full recovery legacy replay. The frozen executable transport is still adapter-specific (not a new algorithm), but it consumes the same sensor-only manifest and local CAS functions as B1. The exact frozen script is split at shutdown; evaluator reads the reference only after replay. A recovery registry holds the historical normalized artifact identity and six payload hashes. The old artifact can expire; fallback is an exact existing normalized cache key, never a hidden raw download. If both fail, rebuild using the existing independent data workflow. No new full data cache or artifact is published. Three datasets' unlimited-retention cross-run storage is not guaranteed.


### B2 retry

`i2nav-retry.json` is the immutable B2-R request. Push of the retry file selects it; manual dispatch can select either request explicitly. Historical payload locks require six exact paths and lowercase 64-character SHA256 values. The retry plan compares them with the independently archived A manifest, not a synthetic manifest derived from the registry. Recovered bytes must still match every lock. No replay or evaluation gate is relaxed.
