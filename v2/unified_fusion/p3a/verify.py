#!/usr/bin/env python3
"""Verify the frozen development baseline and locked recorded-tape assets."""
import csv,hashlib,json,math,os,sys,urllib.request
from pathlib import Path
H=Path(__file__).resolve().parent
U=H.parent
def read(p):return json.loads(Path(p).read_text())
def write(p,v):Path(p).write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
LOCK=read(H/'lock.json')
def freeze():
    f=read(U/'P2_DEVELOPMENT_FREEZE.json')
    assert f['development_frozen'] and f['same_runtime_historical_regression_admitted'] and not f['production_admission'] and not f['main_or_default_promotion']
    assert f['candidate_runtime']==LOCK['runtime']['artifact'] and f['c2_ci_artifact']==LOCK['c2']['artifact']
    assert sha(U/'P2_E_C2_LOCAL_RESULTS.json')==f['c2_review_member_sha256']
    return f
def metadata(key,out):
    freeze()
    a=LOCK[key]['artifact'];url='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(a['id'])
    with urllib.request.urlopen(urllib.request.Request(url,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as r:b=json.load(r)
    actual=dict(id=b['id'],name=b['name'],digest=b['digest'],size_in_bytes=b['size_in_bytes'],expired=b['expired'],run_id=b['workflow_run']['id'],head_sha=b['workflow_run']['head_sha'])
    assert actual==a and not actual['expired'],(key,actual,a)
    write(out,actual)
def tree(key,root):
    root=Path(root);l=LOCK[key];rows=[]
    for p in sorted((x for x in root.rglob('*') if x.is_file()),key=lambda x:x.relative_to(root).as_posix()):
        assert not p.is_symlink()
        rows.append([p.relative_to(root).as_posix(),p.stat().st_size,sha(p)])
    h=hashlib.sha256(json.dumps(rows,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    assert (h,len(rows),sum(x[1] for x in rows))==(l['tree_sha256'],l['file_count'],l['uncompressed_bytes']),(key,h,len(rows))
    if key=='runtime':
        f=freeze();r=read(root/'runtime-binaries.json')
        assert r['executables']==f['executables'] and len(r['linked_objects'])==f['linked_objects']
        assert read(root/'source-receipt.json')==f['source_receipt']
    return root
def intake(key,root,out):
    root=tree(key,root);base=dict(artifact=LOCK[key]['artifact'],formal_accuracy_admitted=False,recorded_hf_input=True,live_frontend_hf_pair=False)
    if key=='fpv2':
        q=read(root/'f2a2/qualification.json');c=read(root/'c6-evidence/qualification.json')
        assert q['recorded_lio'] and not q['formal_admission'] and c['payload_verified'] and c['conversion']['semantic_readback_equal']
        assert not c['conversion']['reference_included'] and not c['conversion']['gnss_included']
        base.update(sequence='ugv_transition00',native_point_source=c['source_lock'],native_normalized_counts=c['conversion']['counts'],reference_in_bundle=False,required_next=['independent reference/time alignment','physical IMU/antenna lever, GNSS clock provenance','native Ouster+IMU+GNSS same-run paired source'])
    else:
        q=read(root/'frontend.json');l=read(root/'tape-lock.json')
        assert q['frontend_native'] and not q['reference_used'] and not q['gnss_published'] and all(x['exact'] for x in q['native_callbacks'].values())
        assert l['normalized_imu_gnss_cdr_equal'] and not l['formal_admission']
        ref=[]
        with (root/'private-reference.csv').open() as f:
            for row in csv.DictReader(f):ref.append([float(row[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')])
        assert len(ref)>100 and all(all(math.isfinite(x) for x in r) for r in ref) and all(b[0]>a[0] for a,b in zip(ref,ref[1:]))
        base.update(sequence=key,source_counts=q['source_counts'],native_lio_rows=q['lio'],reference=dict(rows=len(ref),first_s=ref[0][0],last_s=ref[-1][0],span_s=ref[-1][0]-ref[0][0],sha256=sha(root/'private-reference.csv'),provenance_independent=False,crs_verified=False,physical_pose_frame_verified=False),required_next=['official reference generation and independence','CRS/height datum and antenna/IMU frame evidence','same-run live frontend and HF'])
    write(out,base)
def aggregate(root,out):
    root=Path(root);f=freeze();r4=f['executables'];cases=[]
    for key,arms in [('fpv2',('off','recovery')),('campus',('unweighted','weighted','no_gnss')),('circle',('unweighted','weighted','no_gnss'))]:
        a=[]
        for arm in arms:
            name='p3a-fpv2-'+arm if key=='fpv2' else 'p3a-mag4d-'+key+'-'+arm
            p=root/name;z=dict(dataset='fpv2' if key=='fpv2' else 'mag4d',sequence='ugv_transition00' if key=='fpv2' else key,arm=arm,passed=False)
            try:
                before=read(p/'runtime-before/runtime-binaries.json');after=read(p/'runtime-after/runtime-binaries.json')
                assert before==after and before['executables']==r4 and len(before['linked_objects'])==147
                # All linked-object bytes must match the original runtime receipt, not merely the count.
                assert sha(p/'runtime-before/runtime-binaries.json')==read(U/'p2e_c1/lock.json')['runtime']['files']['runtime-binaries.json']
                rr=read(p/'replay'/('r1-report.json' if key=='fpv2' else 'report.json'))
                assert not rr['formal_admission'] and rr['passed'] and all(rr['checks'].values())
                z.update(passed=True,report=rr,intake=read(p/'data-intake.json'),lio_sha256=sha(p/'replay/C00/lio_local.tum'))
            except Exception as e:z.update(passed=False,error=repr(e))
            a.append(z);cases.append(z)
        if all(x['passed'] for x in a):
            assert len({x['lio_sha256'] for x in a})==1,('different recorded frontend LIO',key)
            assert all(x['intake']==a[0]['intake'] for x in a)
    pair=read(root/'mag4d-paired.json') if (root/'mag4d-paired.json').exists() else {}
    result=dict(stage='P3-A',runtime=f['candidate_runtime'],expected=8,passed=sum(x['passed'] for x in cases),recorded_hf_functional_pass=all(x['passed'] for x in cases) and pair.get('passed') is True,paired_mag4d_diagnostic=pair,cases=cases,formal_new_dataset_accuracy_admission=False,original_17_scope_unchanged=True,promotion=False)
    write(out,result);print(json.dumps({k:v for k,v in result.items() if k!='cases'},indent=2))
    assert result['recorded_hf_functional_pass']
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='metadata':metadata(*sys.argv[2:])
    elif mode=='tree':tree(*sys.argv[2:])
    elif mode=='intake':intake(*sys.argv[2:])
    elif mode=='aggregate':aggregate(*sys.argv[2:])
    else:raise ValueError(mode)
