"""Build capability-only FPV2 registry; never authorize execution."""
import hashlib,json,pathlib,sys
P=pathlib.Path(__file__).parent
sys.path.insert(0,str(P.parent))
from capability_preview import preview,REQUIREMENTS
def load(n):return json.loads((P/n).read_text())
old=load('capability-registry-candidate.json')
inv=load('c6a-source-inventory.json')
archives={a['sequence']:a for a in inv['archives']}
assert len(archives)==27
norm={**load('c6-d2b-receipts.json')['receipts'],**load('c6-d2br2-receipts.json')['receipts']}
runtime={**load('c6-e1r2-receipts.json')['receipts'],'ugv_parking03':load('c6-e1r1-receipt.json')['qualification']}
ref=load('c6-e2b-receipt.json')['sequences']
assert set(norm)==set(runtime)==set(ref) and len(norm)==6
cases=list(old['cases'])
for seq,n in sorted(norm.items()):
    a=archives[seq];r=runtime[seq]['arms']['max_end'];e=ref[seq]
    assert n['semantic_readback_equal'] and n['source_ordered_sha256']==n['readback_ordered_sha256']
    assert not n['gnss_included'] and not n['reference_included']
    assert r['runtime_pass'] and r['scan_timing_pass'] and r['timing_errors']==0
    assert all(x['exact_ordered_match'] for x in r['delivery'].values())
    assert r['delivery']['lidar']['expected_count']==n['counts']['/os_cloud_node/points']
    assert r['delivery']['imu']['expected_count']==n['counts']['/os_cloud_node/imu/data_raw']
    assert not e['independent_accuracy'] and e['arms']['max_end']['runtime_pass']
    identity={'sequence':seq,'archive_sha256':a['sha256'],'semantic_hashes':n['readback_ordered_sha256'],'profile':'fpv2-c6-lio-candidate-v1'}
    key=hashlib.sha256(json.dumps(identity,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    flags={k:False for k in old['cases'][0]['capabilities']}
    flags.update(normalized=True,lio_runtime=True,conditional_reference=True)
    cases.append(dict(dataset='fpv2',sequence=seq,contract_key=key,contract_key_scope='candidate evidence identity, not executable bundle contract',provider='gdrive-rclone',normalization_profile=identity['profile'],observed_counts=n['counts'],capabilities=flags,executable=False,replay_rate=1,timing_policies=[k for k,v in runtime[seq]['arms'].items() if v['runtime_pass']],default_timing_candidate='max_end',timing_policy_selected=False,conditional_reference_diagnostic=e,source=a,conditional_recorded_lio_fusion=(seq=='ugv_transition00'),fusion_profile='c6-fusion-profile-candidate.json' if seq=='ugv_transition00' else None,unresolved=['formal bundle admission','reference point and clock qualification','GNSS physical calibration','live frontend fusion','map qualification']))
assert len(cases)==8 and len({c['sequence'] for c in cases})==8
profiles={k:preview(cases,k) for k in REQUIREMENTS}
assert profiles['lio_runtime']['eligible_count']==8 and profiles['conditional_position_diagnostic']['eligible_count']==8
assert all(v['eligible_count']==0 for k,v in profiles.items() if k not in ('lio_runtime','conditional_position_diagnostic'))
out=dict(schema_version=1,experiment_id='V2-06-C6-G',executable_catalog=False,promotion=False,cases=cases,inventory_count=27,unvalidated_sequences=sorted(set(archives)-{c['sequence'] for c in cases}),conditional_fusion_sequences=['ugv_transition00'])
if __name__=='__main__':
    target=pathlib.Path(sys.argv[1]) if len(sys.argv)>1 else P/'c6-capability-registry-candidate.json'
    target.write_text(json.dumps(out,indent=2,sort_keys=True)+'\n')
    print(json.dumps({'registry_verified':True,'inventory_count':27,'registered_candidates':8,'conditional_fusion':1,'preview_counts':{k:v['eligible_count'] for k,v in profiles.items()},'execution_authorized':False}))
