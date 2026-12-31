"""Keep metadata and survey prerequisites distinct from runtime admission."""
import json,sys
from pathlib import Path
def main(a,b,c,o):
    x,y,z=[json.loads((p/'report.json').read_text()) for p in (a,b,c)]
    assert x['sequence']=='stadtgarten_seq1' and y['sequence']=='stadtgarten_seq2'
    assert x['expected_sha256']!=y['expected_sha256'] and x['revision']==y['revision']
    assert all(t['lfs_sha256_match'] and t['metadata_only'] and not t['raw_payload_verified_this_run'] for t in (x,y))
    assert not z['query_used_to_fit'] and z['reference_evaluator_only'] and not z['georef_qualified']
    p=dict(stage='Map-4R-Stadtgarten-intake',source=x,query=y,survey=z,raw_metadata_pass=True,source_control_geometry_screen=z['source_partition_geometry_screen'],raw_replay_required=True,source_only_map_required=True,source_only_georef_required=True,independent_query_replay_required=True,formal_joint_admission=False,formal_accuracy=False,promotion=False)
    o.mkdir(parents=True,exist_ok=True);(o/'report.json').write_text(json.dumps(p,indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
