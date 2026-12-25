import pathlib,json,csv,numpy as np
P=pathlib.Path
out={}
for arm,root in [('B','baseline'),('C1','fusion'),('C2','fusion')]:
    d=P(root)/'f2a2'/arm
    l=np.loadtxt(d/'lio_local.tum');h=np.loadtxt(d/'hf_optimized.tum')
    result={}
    for name in ('reference_alignment.csv','optimized_state.csv'):
        p=d/name
        with p.open() as f: rows=list(csv.DictReader(f))
        result[name]={'rows':len(rows),'samples':[rows[i] for i in np.linspace(0,len(rows)-1,min(12,len(rows)),dtype=int)] if rows else []}
    a=result['reference_alignment.csv']['samples']
    errors=[]
    for row in a:
        t=float(row['timestamp']);i=np.argmin(abs(l[:,0]-t));j=np.argmin(abs(h[:,0]-t))
        x,y,z,w=[float(row[k]) for k in ('qx','qy','qz','qw')]
        R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
        tr=np.array([float(row[k]) for k in ('tx','ty','tz')])
        errors.append(dict(t=t,alignment_translation_m=float(np.linalg.norm(tr)),aligned_lio_residual_m=float(np.linalg.norm(R@l[i,1:4]+tr-h[j,1:4])),raw_residual_m=float(np.linalg.norm(l[i,1:4]-h[j,1:4])),lio_dt_s=float(l[i,0]-t),hf_dt_s=float(h[j,0]-t)))
    result['alignment_residual_samples']=errors
    out[arm]=result
    print(json.dumps({arm:result}))
P('f2a2-d4a.json').write_text(json.dumps(out,indent=2))
