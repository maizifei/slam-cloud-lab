"""Offline-only CRS/clock discrimination; no fitted transform leaves evaluator."""
import csv,json,sys,hashlib
from pathlib import Path
import numpy as np
def read(p):return json.loads(p.read_text())
def stat(x):
    x=np.asarray(x,float);assert len(x)>0 and np.isfinite(x).all()
    return dict(n=len(x),rms=float(np.sqrt(np.mean(x*x))),median=float(np.median(x)),p95=float(np.percentile(x,95)),max=float(np.max(x)))
def xy(lat,lon,zone):
    # WGS84 Transverse Mercator, standard UTM, northern hemisphere.
    a=6378137.;e2=0.0066943799901413165;ep=e2/(1-e2);k=.9996
    p=np.radians(lat);l=np.radians(lon-(6*zone-183));N=a/np.sqrt(1-e2*np.sin(p)**2)
    T=np.tan(p)**2;C=ep*np.cos(p)**2;A=np.cos(p)*l
    M=a*((1-e2/4-3*e2**2/64-5*e2**3/256)*p-(3*e2/8+3*e2**2/32+45*e2**3/1024)*np.sin(2*p)+(15*e2**2/256+45*e2**3/1024)*np.sin(4*p)-35*e2**3/3072*np.sin(6*p))
    return np.column_stack((500000+k*N*(A+(1-T+C)*A**3/6+(5-18*T+T*T+72*C-58*ep)*A**5/120),k*(M+N*np.tan(p)*(A*A/2+(5-T+9*C+4*C*C)*A**4/24+(61-58*T+T*T+600*C-330*ep)*A**6/720))))
def associate(t,x,at,limit=.15):
    i=np.searchsorted(t,at,side='right');j=np.clip(i,1,len(t)-1)
    valid=(i>0)&(i<len(t))&(t[j]-t[j-1]<=limit)
    out=np.column_stack([np.interp(at,t,x[:,k]) for k in range(x.shape[1])])
    return valid,out
def fit(a,b):
    A=a-a.mean(0);B=b-b.mean(0);u,_,v=np.linalg.svd(A.T@B);R=u@np.diag([1,np.linalg.det(u@v)])@v
    return R,b.mean(0)-a.mean(0)@R
def displacement(t,x):
    dt=np.diff(t);assert np.all(dt>0)
    return dict(horizontal_speed_mps=stat(np.linalg.norm(np.diff(x[:,:2],axis=0),axis=1)/dt),horizontal_step_m=stat(np.linalg.norm(np.diff(x[:,:2],axis=0),axis=1)))
def main(q,m,j,out):
    out.mkdir(parents=True,exist_ok=True)
    qrep=read(q/'query-report.json');mrep=read(m/'map-report.json');old=read(j/'report.json')
    assert qrep['query']==mrep['query']==old['query']=='circle_day_fwd_rev_02'
    assert not old['map_enu_qualified'] and not qrep['promotion'] and not mrep['reference_independent']
    g=np.array([[int(r['header_ns'])*1e-9,int(r['record_ns'])*1e-9,float(r['lat']),float(r['lon']),float(r['alt'])] for r in csv.DictReader((q/'gnss-observations.csv').open()) if int(r['valid_cov'])])
    ref=np.array([[float(r[k]) for k in ('timestamp','x','y','z')] for r in csv.DictReader((m/'circle_day_fwd_rev_02.csv').open())])
    lio=np.load(q/'estimate.npy',allow_pickle=False);assert len(g)==823 and len(ref)==8221 and len(lio)==8214
    assert np.all(np.diff(g[:,0])>0) and np.all(np.diff(ref[:,0])>0) and np.all(np.diff(lio[:,0])>0) and np.all(g[:,2]>0)
    zone=int((np.median(g[:,3])+180)//6)+1;assert np.all(((g[:,3]+180)//6+1)==zone)
    G=xy(g[:,2],g[:,3],zone);valid,M=associate(ref[:,0],ref[:,1:4],g[:,0]);valid2,L=associate(lio[:,0],lio[:,1:4],g[:,0]);ok=valid&valid2
    G=G[ok];M=M[ok];L=L[ok];gt=g[ok];n=len(G)//5;assert n>100
    def score(X,Y):
        R,b=fit(X[:n],Y[:n]);err=np.linalg.norm(X@R+b-Y,axis=1)
        offset=np.median(Y[:n]-X[:n],axis=0);e2=np.linalg.norm(X+offset-Y,axis=1)
        return dict(prefix_n=n,heldout_n=len(X)-n,prefix_SE2=stat(err[:n]),heldout_SE2=stat(err[n:]),heldout_translation_only=stat(e2[n:]),fit_yaw_deg=float(np.degrees(np.arctan2(R[0,1],R[0,0]))))
    # Same full fixed time grid for all shifts, no choosing a transform or offset for runtime.
    shifts=list(range(-10,11,2));grid=[]
    for d in shifts:
        v,b=associate(ref[:,0],ref[:,1:4],gt[:,0]+d)
        grid.append(dict(shift_s=d,n=int(v.sum()),direct_projected_horizontal_m=stat(np.linalg.norm(G[v]-b[v,:2],axis=1))))
    E=np.linalg.norm(G-M[:,:2],axis=1);Z=gt[:,4]-M[:,2]
    r=dict(stage='Map-4J-D07-coordinate-triage',nominal_crs_candidate=f'EPSG:{32600+zone}',crs_certified=False,associated_all_three=len(G),
        previous_prefix_SE2_heldout_m=old['heldout_horizontal_residual_m'],direct_UTM_horizontal=stat(E),direct_UTM_horizontal_prefix=stat(E[:n]),direct_UTM_horizontal_heldout=stat(E[n:]),
        direct_UTM_vertical_absolute=stat(abs(Z)),direct_UTM_median_xy_delta=(np.median(G-M[:,:2],axis=0)).tolist(),direct_vertical_median_delta=float(np.median(Z)),
        GNSS_to_map_reference=score(G,M[:,:2]),LIO_to_map_reference=score(L[:,:2],M[:,:2]),LIO_to_GNSS=score(L[:,:2],G),
        gnss_motion=displacement(gt[:,0],G),map_reference_motion=displacement(gt[:,0],M),lio_motion=displacement(gt[:,0],L),
        fixed_time_shift_grid=grid,clock_correction_selected=False,lever_arm_verified=False,physical_frame_verified=False,reference_independent=False,
        source_artifacts_used_for_runtime=False,formal_accuracy=False,promotion=False)
    (out/'report.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n');print(json.dumps(r,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
