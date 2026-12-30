"""Generate causal witnesses on host; consume with stdlib only inside pinned native container."""
import hashlib,json,math,sqlite3,sys
from pathlib import Path
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):return json.loads(p.read_text())
def queries(rt):
    s=read(rt/'seed.json')
    with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        return list(db.execute("SELECT stamp_ns,bag_ns FROM packets WHERE topic='/livox/points' AND stamp_ns>=? ORDER BY seq",(s['stamp_ns'],)))
def verify_lock(k,manifest_sha,plan_sha):
    assert k['stage']=='E06-B2-E5-E2-R1' and k['dataset']=='D04' and not k['reference_access']
    assert k['runtime_manifest_sha256']==manifest_sha and k['plan_sha256']==plan_sha
    assert k['query_count']==5120 and k['available']==5113 and k['missing']==7
    assert k['lio_receipt_sha256']=='92e096fa8235da37fd1fbeb3847a94f2c83ca41605a37e2afdbdf3c7c75f8fb4'
    assert k['audit_plan_sha256']=='c36a22a4c77b074c6f8a0327dc021c186e266a2f509332636c5e32552b65baf9'
    assert k['source_manifest_sha256']=='716fc184e631c39e0df3a698bf9548651f969e404d6b84c360b650bdc4676192'
def admit_plan(rt,src):
    k=read(src/'lock.json');verify_lock(k,sha(rt/'manifest.json'),sha(src/'plan.jsonl'))
    rows=[json.loads(l) for l in (src/'plan.jsonl').read_text().splitlines()];plan={v['query_ns']:v for v in rows};q=dict(queries(rt))
    assert len(rows)==len(plan)==k['available'] and len(q)==k['query_count'] and set(plan)<=set(q)
    for t,v in plan.items():
        assert v['bag_ns']==q[t] and 0<=v['source_age_ns']==t-v['source_stamp_ns']<=100_000_000
        assert v['source_recv_mono_ns']<=v['source_deadline_mono_ns']
        assert len(v['pose'])==7 and all(math.isfinite(x) for x in v['pose']) and abs(math.sqrt(sum(x*x for x in v['pose'][3:]))-1)<.01
    return plan,k['missing'],k
def prepare(rt,lio,audit,out):
    from e06_b2e5d2_causal import from_full
    from e06_b2e5b_runtime import verify_runtime
    m=verify_runtime('D04',rt);q=queries(rt)
    plan,miss,r=from_full('D04',lio,audit,m,q)
    out.mkdir(parents=True,exist_ok=True)
    p=out/'plan.jsonl';p.write_text(''.join(json.dumps(v,allow_nan=False)+'\n' for v in plan.values()))
    k=dict(stage='E06-B2-E5-E2-R1',dataset='D04',runtime_manifest_sha256=sha(rt/'manifest.json'),plan_sha256=sha(p),query_count=len(q),available=len(plan),missing=len(miss),
       lio_receipt_sha256=sha(lio/'receipt.json'),audit_plan_sha256=sha(audit/'causal-plan.csv'),source_manifest_sha256=sha(lio/'full-lio-source-manifest.json'),reference_access=False)
    (out/'lock.json').write_text(json.dumps(k,indent=2)+'\n');admit_plan(rt,out);print(k,flush=True)
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
