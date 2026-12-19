#!/usr/bin/env python3
"""Compare E quality ablations against D 2x on frozen alignment and identical timestamps."""
import pathlib,json,csv,numpy as np
out=pathlib.Path('evidence07e_compare');out.mkdir(exist_ok=True)
base=1745721018.243785143
windows={'moderate':[465.85,518.75],'severe1':[585.85,680.86],'severe2':[1108.85,1170.75]}
def find(root,name):
    p=list(pathlib.Path(root).rglob(name))
    assert len(p)==1,(root,name,p)
    return p[0]
def data(root,name,delimiter=',',skip=1):
    return np.loadtxt(find(root,name),delimiter=delimiter,skiprows=skip,ndmin=2)
def read(root,name):
    return json.loads(find(root,name).read_text())
def stats(e):
    n=np.linalg.norm(e,axis=1)
    return {'samples':len(e),'rmse_m':float(np.sqrt(np.mean(n*n))),'horizontal_rmse_m':float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),'vertical_rmse_m':float(np.sqrt(np.mean(e[:,2]**2))),'max_m':float(n.max()),'p95_m':float(np.percentile(n,95)),'end_m':float(n[-1])}
def raw_events(root):
    return list(csv.DictReader(find(root,'events.csv').open()))
ref=data('baseline','comparison.csv')
def evaluate(root):
    x=data(root,'comparison.csv')
    t,i,j=np.intersect1d(ref[:,0],x[:,0],assume_unique=True,return_indices=True)
    assert len(t)>10000
    assert np.allclose(ref[i,1:4],x[j,1:4],atol=1.e-6,rtol=0)
    d=x[j];err=d[:,7:10]-d[:,1:4];yawerr=d[:,10:13]-d[:,1:4]
    lio=d[:,4:7]-d[:,1:4]
    ss={'common_samples':len(t),'common_span_s':float(t[-1]-t[0]),'hf_causal_yaw':stats(err),'hf_yaw_fit':stats(yawerr),'lio':stats(lio)}
    events=raw_events(root)
    accepted=np.array([float(z['timestamp'])-base for z in events if z['event']=='gnss_submitted'])
    residual=np.array([float(z['value']) for z in events if z['event']=='gnss_submitted'])
    h=data(root,'traj_online.txt',None,0)
    step=np.linalg.norm(np.diff(h[:,1:4],axis=0),axis=1)
    ss['output_step']={'max_m':float(step.max()),'p99_m':float(np.percentile(step,99)),'over_1m':int((step>1).sum()),'over_2m':int((step>2).sum())}
    ss['submitted_residual']={'count':len(residual),'p50_m':float(np.median(residual)),'p95_m':float(np.percentile(residual,95)),'max_m':float(residual.max())}
    ss['windows']={}
    for name,(b,e) in windows.items():
        m=(t-base>=b)&(t-base<=e)
        assert m.any()
        ss['windows'][name]={'start_s':b,'end_s':e,'hf':stats(err[m]),'lio':stats(lio[m]),'submitted':int(((accepted>=b)&(accepted<=e)).sum())}
    ss['gates']=read(root,'gates.json')
    ss['fusion_summary']=read(root,'fusion_summary.json')
    return ss
def raw_gnss_proxy():
    g=data('baseline','gnss_timeline.csv')
    ori=np.array(read('baseline','enu_origin.json'))
    def ecef(a):
        p=np.deg2rad(a[:,0]);l=np.deg2rad(a[:,1]);h=a[:,2]
        N=6378137./np.sqrt(1-6.6943799901413165e-3*np.sin(p)**2)
        return np.column_stack([(N+h)*np.cos(p)*np.cos(l),(N+h)*np.cos(p)*np.sin(l),(N*(1-6.6943799901413165e-3)+h)*np.sin(p)])
    p,l=np.deg2rad(ori[:2]);R=np.array([[-np.sin(l),np.cos(l),0],[-np.sin(p)*np.cos(l),-np.sin(p)*np.sin(l),np.cos(p)],[np.cos(p)*np.cos(l),np.cos(p)*np.sin(l),np.sin(p)]])
    raw=(ecef(g[:,7:10])-ecef(ori[None,:]))@R.T
    ok=(g[:,0]>=ref[0,0])&(g[:,0]<=ref[-1,0])
    g=g[ok];raw=raw[ok]
    t=g[:,0];truth=np.column_stack([np.interp(t,ref[:,0],ref[:,i]) for i in range(1,4)])
    delta=(truth-raw)[t<=ref[0,0]+20].mean(axis=0)
    err=raw+delta-truth
    submitted={round(float(z['timestamp'])) for z in raw_events('baseline') if z['event']=='gnss_submitted'}
    admitted=np.array([round(x) in submitted for x in t])
    res={}
    for k in (0,1,2):
        for sub in (False,True):
            m=(g[:,6]==k)&(admitted if sub else True)
            if m.any():res[str(k)+('_submitted' if sub else '_all')]=stats(err[m])
    return {'by_class':res,'note':'Raw GNSS antenna ENU translated on the initial 20s; compared to truth internal IMU position, not corrected for rotation of nominal 0.255m lever. Approximate gross-error diagnostic only; not absolute antenna accuracy.'}
res={'baseline':evaluate('baseline'),'raw_gnss_proxy':raw_gnss_proxy(),'variants':{},'note':'D 2x baseline and E 2x variants. No refit after initial 20s. Fixed windows selected from D 1x only for diagnosis; not an independent test set.'}
for name in ('strict_cov','innovation','recovery'):
    try:res['variants'][name]=evaluate(name)
    except (AssertionError,FileNotFoundError,ValueError) as exc:res['variants'][name]={'error':str(exc)}
(out/'comparison.json').write_text(json.dumps(res,indent=2,allow_nan=False)+'\n')
print('E_COMPARE',json.dumps(res,allow_nan=False),flush=True)
