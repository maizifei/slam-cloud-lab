"""Admit ONLY verified Map-1-A candidate to ephemeral per-job auditor."""
import json,shutil,sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
from receipt import read,write,tree,sha
def verify(root,parent):
 root,parent=Path(root),Path(parent)
 l=read(H/'lock.json');tree(l['candidate'],root)
 base=read(parent/'runtime-binaries.json');a=read(root/'runtime-binaries.json')
 assert sha(parent/'runtime-binaries.json')==read(U/'p2e_c1/lock.json')['runtime']['files']['runtime-binaries.json']
 assert a['linked_objects']==base['linked_objects'] and len(a['linked_objects'])==147 and a['executables']['super_lio_node']==base['executables']['super_lio_node'] and a['executables']['rtk_hf_estimator']!=base['executables']['rtk_hf_estimator']
 assert sha(root/'native.tar.zst')==read(U/'p2e_c1/lock.json')['runtime']['files']['native.tar.zst']
 d=read(root/'identity-delta.json');assert d['executables']==a['executables'] and d['parent_artifact']==18019028258 and d['changed_only']=='rtk_hf_estimator' and not d['promotion'] and not d['live_map']
 delta=read(root/'map1a-source-delta.json');r=read(root/'source-receipt.json');b=read(parent/'source-receipt.json')
 expected=json.loads(json.dumps(b));assert delta['parent']==b['source_files']['src/estimator.cpp'] and delta['reversible'] and not delta['map_live']
 expected['source_files']['src/estimator.cpp']=delta['candidate'];expected['source_files']['src/absolute_source_contract.h']=delta['header']
 assert r==expected
 return a
def activate(root,parent):
 a=verify(root,parent)
 q=U/'p2e_b/candidate-lock.json';v=read(q);v['runtime_binaries']=a;write(q,v)
if __name__=='__main__':activate(*sys.argv[1:])
