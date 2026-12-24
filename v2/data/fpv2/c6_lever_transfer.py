import pathlib,json,numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.optimize import least_squares
from reference_audit import exact_ns
P=pathlib.Path
def enu(rows,origin):
    a=np.array([[r['latitude'],r['longitude'],r['altitude']] for r in rows]);lat,lon=np.deg2rad(a[:,:2]).T
    n=6378137/np.sqrt(1-0.00669437999014*np.sin(lat)**2)
    e=np.column_stack(((n+a[:,2])*np.cos(lat)*np.cos(lon),(n+a[:,2])*np.cos(lat)*np.sin(lon),(n*(1-0.00669437999014)+a[:,2])*np.sin(lat)))
    la,lo=lat[0],lon[0];M=np.array([[-np.sin(lo),np.cos(lo),0],[-np.sin(la)*np.cos(lo),-np.sin(la)*np.sin(lo),np.cos(la)],[np.cos(la)*np.cos(lo),np.cos(la)*np.sin(lo),np.sin(la)]])
    return (e-e[0])@M.T
def fit(p,R,y,lever):
    def fun(z):
        l=z[4:] if lever else np.zeros(3)
        return (Rotation.from_euler('z',z[0]).apply(p+R.apply(np.broadcast_to(l,p.shape)))+z[1:4]-y).ravel()
    candidates=[least_squares(fun,np.r_[yaw,y.mean(0)-Rotation.from_euler('z',yaw).apply(p.mean(0)),np.zeros(3) if lever else []],max_nfev=200) for yaw in np.linspace(-np.pi,np.pi,9)[:-1]]
    o=min(candidates,key=lambda x:np.sum(x.fun**2));sv=np.linalg.svd(o.jac,compute_uv=False)
    return o,sv
frozen=json.loads(P('v2/data/fpv2/c6-f1cr1-receipt.json').read_text())['sequences']['ugv_transition00']
out={}
for qpath in P('gnss').rglob('qualification.json'):
    q=json.loads(qpath.read_text());seq=q['sequence'];assert q['discovery_pass']
    matches=[d for d in (P('lio')/seq).rglob('qualification.json') if json.loads(d.read_text()).get('sequence')==seq and (d.parent/'max_end/trajectory.tum').is_file()]
    assert len(matches)==1, f'{seq}: expected one replay qualification with trajectory, found {matches}'
    d=matches[0].parent;assert json.loads(matches[0].read_text())['arms']['max_end']['runtime_pass']
    lines=[l.split() for l in (d/'max_end/trajectory.tum').read_text().splitlines() if l.strip() and not l.startswith('#')]
    t=np.array([exact_ns(l[0]) for l in lines],dtype=np.int64);a=np.array([[float(x) for x in l[1:]] for l in lines]);assert np.all(np.diff(t)>0)
    out[seq]={}
    for side in ('left','right'):
        rows=json.loads((qpath.parent/(side+'-fixed-candidate.json')).read_text());g=np.array([r['stamp_ns'] for r in rows],dtype=np.int64)
        if not len(g):out[seq][side]={'count':0};continue
        assert np.all(np.diff(g)>0)
        i=np.clip(np.searchsorted(t,g),1,len(t)-1);ok=(g>=t[0])&(g<=t[-1])&(t[i]-t[i-1]<=250000000)
        y=enu(rows,None)[ok];g=g[ok];i=i[ok];assert len(g)>10, f'{seq}/{side}: insufficient overlap {len(g)}'
        u=(g-t[i-1])/(t[i]-t[i-1]);p=a[i-1,:3]+u[:,None]*(a[i,:3]-a[i-1,:3]);R=Slerp((t-t[0])/1e9,Rotation.from_quat(a[:,3:]))((g-t[0])/1e9)
        z,sv=fit(p,R,y,False);v,sv2=fit(p,R,y,True)
        cut=len(g)*2//3;train,st=fit(p[:cut],R[:cut],y[:cut],True);base,_=fit(p[:cut],R[:cut],y[:cut],False)
        def held(o,l):
            return float(np.sqrt(np.mean(np.sum((Rotation.from_euler('z',o.x[0]).apply(p[cut:]+R[cut:].apply(np.broadcast_to(l,p[cut:].shape)))+o.x[1:4]-y[cut:])**2,axis=1))))
        rms=lambda o:float(np.sqrt(np.mean(np.sum(o.fun.reshape(-1,3)**2,axis=1))))
        r=dict(count=len(rows),overlap=len(g),leading_gap_s=float((g[0]-t[0])/1e9),trailing_gap_s=float((t[-1]-g[-1])/1e9),zero_lever_rms_m=rms(z),free_lever_rms_m=rms(v),candidate_lever_m=v.x[4:].tolist(),jacobian_singular_values=sv2.tolist(),train_lever_m=train.x[4:].tolist(),heldout_zero_rms_m=held(base,np.zeros(3)),heldout_free_rms_m=held(train,train.x[4:]),admitted=False)
        # Freeze transition-derived lever; fit only yaw/translation on target prefix.
        # Compare zero and candidate using identical prefix and held-out observations.
        cases={'zero':np.zeros(3),'transition_frozen':np.array(frozen[side]['train_lever_m'])}
        tests={}
        for name,lever in cases.items():
            pp=p+R.apply(np.broadcast_to(lever,p.shape))
            o,_=fit(pp[:cut],R[:cut],y[:cut],False)
            err=Rotation.from_euler('z',o.x[0]).apply(pp)+o.x[1:4]-y
            tests[name]={'lever_m':lever.tolist(),'train_rms_m':float(np.sqrt(np.mean(np.sum(err[:cut]**2,axis=1)))),'heldout_rms_m':float(np.sqrt(np.mean(np.sum(err[cut:]**2,axis=1))))}
        r['fixed_lever_tests']=tests
        r['cross_sequence']=seq=='ugv_parking03'
        out[seq][side]=r;print(json.dumps({seq:{side:r}}))
assert set(out)=={'ugv_parking03','ugv_transition00'}
P('c6-f1d.json').write_text(json.dumps(dict(scope='frozen transition training lever transfer to parking; conditional same platform assumption; no physical calibration or admission',sequences=out),indent=2))
