"""Re-audit immutable F1 balanced-26 archive, restore exact CDR source.
No re-replay, no coverage-gate override, no reference access.
"""
import json,shutil,sys
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3d'))
import schedule_runner as r
sys.path.insert(0,str(U/'p3ar1'))
import receipt
p=r.p
def run(archive,live,prior,baseline,out):
    key='map3-F1-balanced-26-evidence';case='watchdog-balanced-26'
    L=receipt.read(H/'ARTIFACT_LOCK.json');receipt.tree(L[key],archive)
    receipt.tree(receipt.read(U/'map3f/ARTIFACT_LOCK.json')['map3-E1-balanced-26-evidence'],baseline)
    receipt.tree(receipt.read(U/'map2e/ARTIFACT_LOCK.json')['input'],live)
    receipt.tree(receipt.read(U/'map2f/ARTIFACT_LOCK.json')['G-anchor-input'],prior)
    src=archive/'arm';before=p.read(src/'JOINT-report.json');assert before['stage']=='Map-3-A' and before['passed']
    assert before['actual_graph_factors']==dict(LioAbsolute=5864,GNSS_fixed=1117,MapAbsolute=438) and before['map_factors_inside_largest_fixed_gap']==430
    assert not before['coverage_screen_pass'] and not (src/'SCHED_SHA256SUMS').exists()
    ex=p.read(src/'execution.json');assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive'] and ex['wall_s']>=r.j.P['full_duration_s']
    a=p.read(archive/'runtime-before/runtime-binaries.json');b=p.read(archive/'runtime-after/runtime-binaries.json')
    assert a==b and len(a['linked_objects'])==147
    # Rebuild only the original joint source tape and retained map using
    # the precise pre-existing prepare contract, no sensor or estimator replay.
    r.prepare(live,prior,case)
    for n in ('bag-input.json','original-live-bag-input.json','joint-input.json','plan.json','georef.json','roster.json','spatial-map.json','scheduler-config.json'):
        assert p.read(live/n)==p.read(src/n),n
    assert p.sha(live/'core.yaml')==p.sha(src/'core.yaml')
    assert p.read(live/'INPUT_RECEIPT.json')==p.read(src/'INPUT_RECEIPT.json')
    s=p.read(src/'source.json');t=p.read(live/'source.json');assert t['map_rows']==[];s['map_rows']=[]
    assert s==t
    x=yaml.safe_load((live/'adapter.yaml').read_text());y=yaml.safe_load((src/'adapter.yaml').read_text())
    k='/rtk_hf_estimator';outdir=p.read(src/'output-path-receipt.json')
    assert x[k]['ros__parameters']['adapter']['output_dir']==outdir['previous_output_dir']
    x[k]['ros__parameters']['adapter']['output_dir']=outdir['actual_output_dir'];assert x==y
    assert yaml.safe_load((live/'qos.yaml').read_text())==yaml.safe_load((src/'qos.yaml').read_text())
    assert not out.exists();out.parent.mkdir(parents=True,exist_ok=True);shutil.copytree(src,out)
    shutil.move(str(live/'bag'),str(out/'bag'))
    for n in ('map.pcd','retained-map.pcd'):shutil.copyfile(live/n,out/n)
    r.audit(out,case,baseline)
    j=p.read(out/'JOINT-report.json');assert j['stage']=='Map-3-F1' and j['scheduler_integrity_pass']
    assert j['actual_graph_factors']==before['actual_graph_factors'] and j['map_factors_inside_largest_fixed_gap']==430
    assert not j['coverage_screen_pass'] and not j['anchor_consistency']['old_mixed_matrix_gate_pass']
    assert j['anchor_consistency']['physical_repeatability_pass']
    assert all(p.sha(f)==p.sha(out/'run'/f.name) for f in (src/'run').iterdir() if f.is_file())
    z=dict(stage='Map-3-F1-R1',original_run=52635278552,original_artifact_id=L[key]['artifact']['id'],
        original_job_failed=True,old_matrix_gate_failed=True,original_all_scan_coverage_screen_pass=False,
        exact_archive_and_source_CDR=True,all_raw_run_files_unchanged=True,native_replay_repeated=False,
        original_map_factor_count=438,original_gap_map_factor_count=430,integrity_reaudit_only=True,
        formal_accuracy_admission=False,promotion=False)
    j['archive_recovery']=z;p.write(out/'JOINT-report.json',j);p.write(out/'RECOVERY26.json',z)
    shutil.rmtree(out/'bag');(out/'map.pcd').unlink();(out/'retained-map.pcd').unlink()
    print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
