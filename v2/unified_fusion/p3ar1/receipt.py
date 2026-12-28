"""Exact archived artifact metadata and extracted member lock; no substitutions."""
import hashlib,json,os,sys,urllib.request
from pathlib import Path
H=Path(__file__).resolve().parent
def read(p):return json.loads(Path(p).read_text())
def write(p,v):Path(p).write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
def sha(p):
 with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def tree_info(root):
 root=Path(root);rows=[]
 for p in sorted((p for p in root.rglob('*') if p.is_file()),key=lambda p:p.relative_to(root).as_posix()):
  assert not p.is_symlink()
  rows.append([p.relative_to(root).as_posix(),p.stat().st_size,sha(p)])
 return dict(tree_sha256=hashlib.sha256(json.dumps(rows,sort_keys=True,separators=(',',':')).encode()).hexdigest(),file_count=len(rows),uncompressed_bytes=sum(x[1] for x in rows))
def meta(x):
 a=x['artifact'];u='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(a['id'])
 with urllib.request.urlopen(urllib.request.Request(u,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as r:b=json.load(r)
 z=dict(id=b['id'],name=b['name'],digest=b['digest'],size_in_bytes=b['size_in_bytes'],expired=b['expired'],run_id=b['workflow_run']['id'],head_sha=b['workflow_run']['head_sha'])
 assert z==a and not z['expired'],(z,a)
 return z
def tree(x,root):
 assert tree_info(root)==x['tree'],(root,tree_info(root),x['tree'])
if __name__=='__main__':
 mode,lock,*args=sys.argv[1:];L=read(lock)
 if mode=='metadata':
  out={k:meta(v) for k,v in L.items()};write(args[0],out)
 elif mode=='tree':tree(L[args[0]],args[1])
 else:raise ValueError(mode)
