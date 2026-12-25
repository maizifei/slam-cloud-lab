import pathlib,json,numpy as np
P=pathlib.Path
out={}
for arm,root in [('B','baseline'),('C1','fusion'),('C2','fusion')]:
    d=P(root)/'f2a2'/arm
    result={}
    for p in sorted(d.glob('*')):
        if not p.is_file():continue
        if p.suffix in ('.tum','.txt') and ('tum' in p.name or p.name=='traj_online.txt'):
            a=np.loadtxt(p,ndmin=2)
            if not a.size:continue
            x=a[:,1:4];dt=np.diff(a[:,0]);step=np.linalg.norm(np.diff(x,axis=0),axis=1)
            result[p.name]=dict(rows=len(a),first=a[0].tolist(),last=a[-1].tolist(),min_xyz=x.min(0).tolist(),max_xyz=x.max(0).tolist(),path_m=float(step.sum()),max_step_m=float(step.max()),max_gap_s=float(dt.max()),nonmonotonic=int((dt<=0).sum()),samples=a[np.linspace(0,len(a)-1,12,dtype=int)].tolist())
        elif p.name in ('events.csv','heading_alignment.txt','enu_origin.json','adapter_summary.json','params.yaml','hf.log','alignment.csv','states.csv'):
            s=p.read_text(errors='replace').splitlines()
            result[p.name]={'lines':len(s),'head':s[:12],'tail':s[-12:]}
    out[arm]=result
    print(json.dumps({arm:result}))
P('f2a2-diagnostic.json').write_text(json.dumps(out,indent=2))
