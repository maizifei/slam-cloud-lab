import pathlib,json,collections,numpy as np
P=pathlib.Path
out={}
for arm,root in [('B','baseline'),('C1','fusion'),('C2','fusion')]:
 d=P(root)/'f2a2'/arm
 groups=collections.defaultdict(list)
 for line in (d/'hf.log').read_text(errors='replace').splitlines():
  if 'HF_E2BR_ASSOC,' in line:
   a=line.split('HF_E2BR_ASSOC,',1)[1].split(',')
   if len(a)==6:
    groups[a[0]].append([float(x) for x in a[1:]])
 q={}
 for k,v in groups.items():
  a=np.array(v);good=a[:,4]==1
  q[k]=dict(total=len(a),accepted=int(good.sum()),rejected=int((~good).sum()),nonfinite_graph_time=int((~np.isfinite(a[:,1])).sum()),first=a[:5].tolist(),last=a[-5:].tolist())
 out[arm]=dict(association=q,trace_files=[str(p.relative_to(d)) for p in d.rglob('*') if p.is_file()],summary=json.loads((d/'adapter_summary.json').read_text()))
 print(json.dumps({arm:out[arm]}))
P('f2a2-d4b.json').write_text(json.dumps(out,indent=2))
