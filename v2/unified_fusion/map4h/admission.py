"""Evidence-only candidate join. Never promote a sequence based on a dataset-level
capability or use another sequence's LIO as the query's LIO."""
import hashlib,json,sys
from pathlib import Path
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main(u,partner,out):
    out.mkdir(parents=True,exist_ok=True)
    d=u/'v2/unified_fusion/datasets';p=partner/'v2/prior_map_benchmark'
    paths={'fpv2':d/'fpv2/c6-capability-registry-candidate.json','mag_lio':d/'mag4d/final-qualification.json',
        'mag_catalog':d/'mag4d/sequence-catalog.json','mag_sensor':d/'mag4d/sensor-contract.json','mag_reference':d/'mag4d/reference-contract.json',
        'D07':p/'evidence/e05/D07/qualification-r4.json','D05':p/'D05.json'}
    x={k:read(v) for k,v in paths.items()};mag=x['mag_lio'];s=x['mag_sensor'];r=x['mag_reference'];d07=x['D07']
    query='circle_day_fwd_rev_02';mapseq='circle_day_fwd_rev_06';catalog={v['sequence']:v for v in x['mag_catalog']['sequences']}
    assert query in catalog and mapseq in catalog and query!=mapseq
    assert any(v['path']==f'maps/{mapseq}.ply' for v in d07['files']) and any(v['path'].startswith(f'bags/{query}/') for v in d07['files'])
    fpv=[dict(sequence=v['sequence'],capabilities=v['capabilities'],unresolved=v.get('unresolved',[]),executable=v['executable']) for v in x['fpv2']['cases']]
    report=dict(stage='Map-4H-admission-audit',input_sha256={k:sha(v) for k,v in paths.items()},formal_accuracy=False,promotion=False,
       D07=dict(dataset='mag4d',query=query,map_source=mapseq,query_source_locked=d07['full_query_bag_downloaded'],source_files=d07['files'],
           query_catalog_status=catalog[query]['status'],query_native_lio_qualification=mag['lio'].get(query),
           map_source_native_lio_qualification=mag['lio'].get(mapseq),reference_matches=d07['matched'],reference_rows=d07['reference_rows'],
           reference_geometry_witness=d07['geometry_witness_count'],registration_ready=d07['registration_ready'],pose_frame_verified=d07['pose_frame_verified'],
           gnss=s['gnss'],imu=s['imu'],hard_sync_independently_verified=s['hard_sync_independently_verified'],reference_contract=r,
           next='Qualify query-circle02 native LIO on exact locked query bag; use independent map06 and diagnostic one-seed only after pose/frame/clock contract; standalone GNSS is a separate arm, not RTK.'),
       FPV2=dict(cases=fpv,eligible_joint_sequences=[v['sequence'] for v in fpv if all(v['capabilities'].get(k,False) for k in ('clock_qualified','gnss_qualified','prior_map_qualified','map_enu_qualified','independent_reference'))],
           next='Close sequence-specific clock/map registration and GNSS lever-arm gates; do not substitute another sequence reference.'),
       D05=dict(signals=x['D05']['signals'],source_probe_pass=x['D05']['passed'],formal_accuracy=x['D05']['formal_accuracy'],
           next='Map-only indoor candidate: require query tape/native LIO, independent map provenance, motion capture coverage and frame. No GNSS qualification established by this probe.'))
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
