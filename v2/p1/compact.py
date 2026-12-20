"""Keep compact pair reports even when a replay/gate failed; do not copy logs or trajectories."""
from pathlib import Path
import shutil,sys
root=Path(sys.argv[1]);dst=Path(sys.argv[2]);dst.mkdir(parents=True,exist_ok=True)
allowed={'repeatability.json','paired_metrics.json','qualification.json','provenance.json','evaluation.json','input_audit.json','comparison.json','resolved-plan.json','gate-migration.json','gate-migration.patch','binary-sha256.txt','adapter-self-test.txt','converted_hashes.txt','sha256.json','adapter_params.yaml','super_lio.yaml','experiment.yaml','adapter_summary.json','runtime.json','accuracy.json','gates.json','trajectory_stats.json','gate_decisions.json','startup_gate.json','source-revisions.txt','sensor_delivery_audit.json','contract_used.json','cache-fingerprints.txt'}
for p in root.rglob('*'):
    if p.is_file() and p.name in allowed and p.stat().st_size<=4*1024**2:
        q=dst/p.relative_to(root);q.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,q)
