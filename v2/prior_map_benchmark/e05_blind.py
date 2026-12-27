"""Export opaque absolute-pose-free query geometry for the independent GLoc track."""
from pathlib import Path
import json,sys,hashlib,shutil
from prepare import digest
from e05_bounded import verify_fixture
def export(ds,root,out):
    f,l,r=verify_fixture(ds,root)
    c=out/'consumer';e=out/'evaluator'
    (c/'queries').mkdir(parents=True);e.mkdir()
    shutil.copyfile(f/'map.pcd',c/'map.pcd')
    a=[];b=[]
    for row in l['frames']:
        # No ranking by time and no pose, timestamps or old input filenames in consumer index.
        ident=hashlib.sha256(('E05/opaque/v1/'+ds+'/'+row['sha256']).encode()).hexdigest()[:24]
        rel='queries/'+ident+'.pcd'
        shutil.copyfile(f/row['scan'],c/rel)
        assert digest(c/rel)==row['sha256']
        a.append(dict(query_id=ident,file=rel,sha256=row['sha256']))
        b.append(dict(query_id=ident,source_ns=row['ns'],rank=row['rank'],split=row['split'],pose_reference=r[row['ns']]))
    ids={x['query_id'] for x in a};assert len(ids)==len(a)==32
    a.sort(key=lambda x:x['query_id']);b.sort(key=lambda x:x['query_id'])
    m=dict(dataset=ds,map='map.pcd',map_sha256=l['map_sha256'],queries=a,query_count=32,mode='no pose prior, no odometry, no timestamps',promotion=False)
    (c/'index.json').write_text(json.dumps(m,indent=2)+'\n')
    (e/'index.json').write_text(json.dumps(dict(dataset=ds,consumer_index_sha256=digest(c/'index.json'),reference=b,formal_accuracy=False,promotion=False),indent=2)+'\n')
    assert {p.name for p in c.iterdir()}=={'map.pcd','queries','index.json'}
    assert all(set(x)=={'query_id','file','sha256'} for x in a)
    print(ds,'opaque queries',len(a),'consumer manifest',digest(c/'index.json'))
if __name__=='__main__':export(sys.argv[1],*map(Path,sys.argv[2:]))
