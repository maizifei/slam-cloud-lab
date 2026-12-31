"""New independent survey pair: metadata-only raw binding, isolated control audit.
Neither action creates a map, computes a query transform, or runs HF."""
import sys,json,urllib.request,hashlib
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[3]
U=Path(__file__).resolve().parent.parent
def read(p):return json.loads(p.read_text())
def write(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def source(seq,out):
    g=next(x for x in read(R/'datasets/registry.json')['datasets'] if x['id']=='rtk-slam')['source']
    a=next(x for x in g['files']+[g['additional_sequence']] if x['sequence']==seq)
    c=read(R/'v2/data/catalog.json')['datasets']['rtk-slam']
    if seq in c['sequences']:assert c['sequences'][seq]['sha256']==a['sha256'] and c['sequences'][seq]['bytes']==a['bytes']
    assert c['source']['revision']==g['revision']
    rel=f'ros2/{seq}/{seq}.db3'
    url=f"https://huggingface.co/api/datasets/Willyzw/rtk-slam-dataset/tree/{g['revision']}/ros2/{seq}?recursive=false"
    with urllib.request.urlopen(urllib.request.Request(url,headers={'User-Agent':'slam-cloud-lab-metadata-probe'}),timeout=90) as r:
        x=json.load(r)
    files=[f for f in x if f['path']==rel and f['type']=='file'];assert len(files)==1
    f=files[0];l=f['lfs'];h=l.get('oid',l.get('sha256'));assert h.removeprefix('sha256:')==a['sha256']
    size=int(f['size']);assert size==int(l['size']) and size>0
    if 'bytes' in a:assert size==a['bytes']
    b=read(R/'v2/benchmark_pair/c3/b4-d-results.json');assert len(b['rows'])==17
    prior=next(x for x in b['rows'] if x['dataset']=='rtk-slam' and x['sequence']==seq)
    assert prior['metric_pass'] and prior['strict_association_pass']
    write(out/'report.json',dict(stage='Map-4R-Stadtgarten-source-metadata',sequence=seq,role='source_only_map' if seq.endswith('1') else 'query_only',location=rel,revision=g['revision'],expected_sha256=a['sha256'],lfs_sha256_match=True,remote_size=size,previously_locked_bytes=a.get('bytes'),metadata_only=True,raw_payload_verified_this_run=False,prior_C3_pass=True,formal_accuracy=False,promotion=False))
def survey(out):
    sys.path.insert(0,str(U/'map0'))
    from audit_construction import controls,LOCK
    root=out.parent/'private-controls';root.mkdir(exist_ok=True)
    names=['stadtgarten_seq1','stadtgarten_seq2'];m={}
    for seq in names:
        a=controls(seq,root)
        m[seq]={x['point_id']:np.array([float(x[k]) for k in ('easting','northing','height')]) for x in a}
        assert len(m[seq])==len(a) and all(np.isfinite(x).all() for x in m[seq].values())
    a,b=(m[k] for k in names);ids=sorted(a);common=sorted(set(a)&set(b))
    def geometry(d,ids):
        x=np.array([d[k] for k in ids]);return dict(count=len(x),horizontal_centered_rank=int(np.linalg.matrix_rank(x[:,:2]-x[:,:2].mean(0))),span_m=np.ptp(x,axis=0).tolist())
    fit,held=ids[::2],ids[1::2]
    g,h=geometry(a,fit),geometry(a,held)
    # Do not assume a survey control roster alone proves map overlap or qualification.
    delta=np.array([np.linalg.norm(a[k]-b[k]) for k in common])
    write(out/'report.json',dict(stage='Map-4R-Stadtgarten-survey-audit',official_hashes={k:LOCK['official']['sha256'][k] for k in names},source=geometry(a,ids),query=geometry(b,sorted(b)),source_fit= g,source_heldout=h,source_fit_ids=fit,source_heldout_ids=held,common_control_ids=len(common),common_coordinate_delta_max_m=float(max(delta)) if len(delta) else None,source_partition_geometry_screen=all(z['count']>=8 and z['horizontal_centered_rank']==2 for z in (g,h)),query_used_to_fit=False,reference_evaluator_only=True,no_map_overlap_claim=True,georef_qualified=False,formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*a=sys.argv[1:];assert mode in ('source','survey')
    if mode=='source':source(a[0],Path(a[1]))
    else:survey(Path(a[0]))
