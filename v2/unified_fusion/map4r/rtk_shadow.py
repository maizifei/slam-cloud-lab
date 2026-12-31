"""Direct archived CDR/body hash, offline nonadmitting transfer preflight.
Full historical roster in CI; local preflight checks all rejects and accepted sample."""
import sys,hashlib,json,time,collections as C
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4o'))
import normal_model as n
sys.path.insert(0,str(U/'map2f'))
import joint as j
CHOSEN='r30_45'
def select_map(o,case):
    assert case in ('full','normal-priority-26')
    if case=='full':
        assert not (o/'spatial-map.json').exists()
        return o/'map.pcd'
    sys.path.insert(0,str(U/'map3f'))
    import normal_retention as m
    if not (o/'spatial-map.json').exists():m.prepare(o)
    m.verify(o);return o/'retained-map.pcd'

def rows(arm):return [json.loads(x) for x in (arm/'run/producer.jsonl').open()]

def main(inp,baseline,out,case,all_rows=False):
    out.mkdir(parents=True,exist_ok=True)
    # only map copied into model workspace, no reference or GNSS needed
    import shutil
    shutil.copyfile(inp/'map.pcd',out/'map.pcd')
    map_path=select_map(out,case)
    n.build(map_path,out/'model');m,v=n.load(map_path,out/'model')
    ro={x['source_ns']:x for x in n.read(inp/'roster.json')};raw={}
    for topic,delivery,b in j.p.rows(inp/'bag'):
        if topic!=j.SCAN:continue
        t=j.p.epoch(b);r=ro[t];size=r['point_count']*12
        # locate exact original contiguous XYZ payload by its locked digest;
        # verify raw source/header/delivery and complete length, not a guess.
        assert delivery==r['release_ns'];found=[]
        for tail in range(0,9):
            end=len(b)-tail;v0=b[end-size:end]
            if hashlib.sha256(v0).hexdigest()==r['xyz_sha256']:found.append(v0)
        assert len(found)==1;raw[t]=np.frombuffer(found[0],dtype='<f4').reshape(-1,3).astype(float)
    assert set(raw)==set(ro) and len(raw)==562
    old=rows(baseline/'arm');assert len(old)==562
    checks=[];accepted=[x for x in old if x['reason']=='published']
    sample={x['source_ns'] for x in accepted[::max(1,len(accepted)//12)]}
    for x in old:
        if 'geometry' not in x or (x['reason']=='published' and not all_rows and x['source_ns'] not in sample):continue
        t=x['source_ns'];seed=np.asarray(x['seed_T_map_imu']);g=x['geometry']
        A,b=n.solve_guard(m,raw[t],seed);assert b['reason']==g['reason']
        if A is not None and x['reason']=='published':assert np.max(abs(A-np.asarray(x['T_map_imu'])))<1e-5
        start=time.monotonic();B,z=n.solve_extra(v[CHOSEN],raw[t],seed,(A,b))
        if A is not None:assert B is not None and np.array_equal(A,B)
        if b['reason']!='support':assert z['reason']==b['reason'] and not z['extra_attempted']
        if B is not None and z['extra_attempted']:assert z['split']['passed']
        checks.append(dict(source_ns=t,baseline=b['reason'],candidate=z['reason'],extra=z['extra_attempted'],extra_ms=1000*(time.monotonic()-start)))
    if all_rows:assert len(checks)==562
    report=dict(all_epochs=all_rows,stage='Map-4R-RTK-shadow-preflight',case=case,exact_CDR_xyz_hashes=len(raw),historical_roster=562,checked=len(checks),
      prior_dispositions=dict(C.Counter(x['baseline'] for x in checks)),candidate_dispositions=dict(C.Counter(x['candidate'] for x in checks)),
      added=sum(x['baseline']!='accepted' and x['candidate']=='accepted' for x in checks),lost=sum(x['baseline']=='accepted' and x['candidate']!='accepted' for x in checks),
      actual_HF_admission=False,reference_absent=True,formal_accuracy=False,promotion=False)
    n.write(out/'report.json',report);n.write(out/'rows.json',checks);print(report)
if __name__=='__main__':main(*map(Path,sys.argv[1:4]),sys.argv[4],len(sys.argv)>5 and sys.argv[5]=="full")
