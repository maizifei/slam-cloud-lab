"""Integrity-only recovery of the completed tiles-25 run.
The original <20 map-factor coverage failure remains a failure.
"""
import json,shutil,sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3b'))
import recover_joint as rec
sys.path.insert(0,str(U/'map3c'))
import spatial
from spatial_geometry import prepare,verify
p=rec.p;receipt=rec.receipt;P=rec.P
def run(archive,live,prior,baseline,out):
    key='map3-C1-tiles-25-evidence';case='tiles-25';src=archive/'arm';d=src/'run'
    lock=receipt.read(H/'ARTIFACT_LOCK.json')
    receipt.tree(lock[key],archive);receipt.tree(receipt.read(U/'map2e/ARTIFACT_LOCK.json')['input'],live)
    receipt.tree(receipt.read(U/'map2f/ARTIFACT_LOCK.json')['G-anchor-input'],prior)
    receipt.tree(receipt.read(U/'map3b/ARTIFACT_LOCK.json')['map3-A1-K12-MS-guard-evidence'],baseline)
    ex=p.read(src/'execution.json');assert ex['estimator_exit']==ex['player_exit']==0 and ex['estimator_alive'] and ex['wall_s']>=P['full_duration_s']
    assert p.read(archive/'runtime-before/runtime-binaries.json')==p.read(archive/'runtime-after/runtime-binaries.json')
    assert len(p.read(archive/'runtime-before/runtime-binaries.json')['linked_objects'])==147
    old=p.read(live/'bag-input.json');oldg=p.read(prior/'input.json');q=p.read(src/'bag-input.json')
    l=list(p.rows(live/'bag'));g=list(p.rows(prior/'bag'));assert p.fingerprint(l)==old and p.fingerprint(g)==oldg
    gn=[x for x in g if x[0]==rec.GNSS];priority={rec.IMU:0,rec.LIO:1,rec.ANCHOR:2,rec.GNSS:3,rec.SCAN:4}
    assert p.fingerprint(sorted(l+gn,key=lambda x:(x[1],priority[x[0]])))==q
    assert p.read(src/'original-live-bag-input.json')==old and set(q)==set(old)|{rec.GNSS}
    assert all(q[k]==v for k,v in old.items()) and q[rec.GNSS]==oldg[rec.GNSS]
    del l,g,gn
    a=p.read(src/'source.json');b=p.read(prior/'source.json')
    assert all(a[k]==b[k] for k in ('gnss_rows','eligible_gnss_ns','source_bootstrap')) and a['arm']=='J050' and not a['query_truth_read']
    assert p.read(src/'plan.json')==P==p.read(prior/'plan.json')
    assert p.sha(src/'core.yaml')==p.sha(live/'core.yaml')==p.sha(prior/'core.yaml')
    assert p.sha(src/'georef.json')==p.sha(prior/'georef.json')
    c,act=rec.norm_cfg(src/'adapter.yaml');base,ba=rec.norm_cfg(live/'adapter.yaml');_,oa=rec.norm_cfg(prior/'adapter.yaml')
    assert act['output_dir'].endswith('/evidence/arm/run') and p.read(src/'output-path-receipt.json')['actual_output_dir']==act['output_dir']
    e=dict(ba,enable_gnss=True,joint_map_enu_mode='joint',output_dir=act['output_dir'],
       joint_georef_sha256=oa['joint_georef_sha256'],joint_gnss_tape_sha256=oa['joint_gnss_tape_sha256'])
    base['/rtk_hf_estimator']['ros__parameters']['adapter']=e;assert c==base and act==e and p.sha(src/'georef.json')==act['joint_georef_sha256']
    # Native outputs go into a new directory unchanged. Re-materialize geometry
    # from the exact original map solely to verify the archived retention receipt.
    assert not out.exists();shutil.copytree(src,out)
    original=p.sha(live/'map.pcd');shutil.copyfile(live/'map.pcd',out/'map.pcd')
    expected=p.read(src/'spatial-map.json')
    assert expected==prepare(out,case,original)==verify(out,original,case)==spatial.LOCK[case]
    assert p.sha(out/'spatial-map.json')==p.sha(src/'spatial-map.json')
    assert p.read(d/'adapter_summary.json')['map_submitted']==2
    rec.audit(out,spatial.POLICY,diagnostic_low_map_count=True)
    spatial.post_audit(out,case,baseline,expected)
    j=p.read(out/'JOINT-report.json')
    assert j['diagnostic_only'] and not j['original_map_count_screen_pass'] and j['actual_graph_factors']['MapAbsolute']==2
    j.update(native_replay_repeated=False,source_artifact_id=lock[key]['artifact']['id'],actual_map_coverage_failure=True)
    p.write(out/'JOINT-report.json',j)
    (out/'map.pcd').unlink();(out/'retained-map.pcd').unlink()
    assert all(p.sha(x)==p.sha(out/'run'/x.name) for x in d.iterdir() if x.is_file())
    p.write(out/'RECOVERY25.json',dict(original_run=52552726441,artifact_id=lock[key]['artifact']['id'],native_output_unchanged=True,
        native_replay_repeated=False,source_CDR_exact=True,original_minimum_map_factors=20,actual_map_factors=2,
        coverage_gate_failed=True,integrity_only=True,formal_accuracy_admission=False,promotion=False))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
