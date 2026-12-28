"""Only geometry and G1 map/index/witness receipts; no reference."""
import json,sys,hashlib,shutil
from pathlib import Path as P
import numpy as np
sys.path.insert(0,str(P(__file__).resolve().parents[1]/'gloc3'))
from geometry import sha,dump
raw,g1,hold,out=map(P,sys.argv[1:5]);out.mkdir(parents=True,exist_ok=True)
meta=json.loads((g1/'manifest.json').read_text());old=json.loads((raw/'manifest.json').read_text());w=json.loads((hold/'manifest.json').read_text());assert meta['mode']==old['mode']==w['mode']=='jeplo'
assert sha(g1/'map.npy')==meta['map_sha256']==old['map_sha256'];shutil.copyfile(g1/'map.npy',out/'map.npy');shutil.copytree(g1/'anchors',out/'anchors')
oldq={q['id']:q for q in old['queries']};wm={q['id']:q for q in w['queries']}
T=np.diag([1.,-1.,-1.,1.])
for q in meta['queries']:
    id=q['id'];path=raw/(id+'.npy');assert sha(path)==oldq[id]['sha256']==q['source_sha256']
    x=np.load(path,allow_pickle=False);rng=np.random.default_rng(int.from_bytes(hashlib.sha256(('jeplo'+id+'GLoc2B').encode()).digest()[:8],'little'));perm=rng.permutation(len(x));n=3*len(x)//4
    assert sha(hold/(id+'.npy'))==wm[id]['sha256']==q['witness_sha256'] and np.array_equal(x[perm[n:]],np.load(hold/(id+'.npy'),allow_pickle=False))
    np.save(out/(id+'.npy'),(x[perm[:n]]@T[:3,:3].T).astype(np.float32))
    q['G1_gravity_available']=q['gravity']['valid'];q['gravity']={'valid':True,'reason':'nominal_fixed_mount_only_not_measured_gravity','T_level_query':T.tolist()};q['solver_sha256']=sha(out/(id+'.npy'))
meta['scope']='M0_nominal_fixed_mount_no_measured_gravity_no_position_or_yaw'
dump(out/'manifest.json',meta)
print('M0 same 24 queries, same witness and map index:',len(meta['anchors']),flush=True)
