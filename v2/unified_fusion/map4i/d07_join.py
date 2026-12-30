"""Isolated diagnostic query-reference / standalone GNSS spatial and temporal
join, after LIO runtime. Registration is evaluation-only, not runtime alignment."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
Q='circle_day_fwd_rev_02'
def read(p):return json.loads(p.read_text())
def stat(d):
    return dict(n=len(d),rms=float(np.sqrt(np.mean(np.square(d)))),median=float(np.median(d)),p95=float(np.percentile(d,95)),max=float(max(d))) if len(d) else None
def enu(llh):
    a=6378137.;e2=6.69437999014e-3
    lat,lon=np.deg2rad(llh[:,:2]).T;h=llh[:,2];N=a/np.sqrt(1-e2*np.sin(lat)**2)
    xyz=np.column_stack(((N+h)*np.cos(lat)*np.cos(lon),(N+h)*np.cos(lat)*np.sin(lon),(N*(1-e2)+h)*np.sin(lat)))
    x,y=lat[0],lon[0];R=np.array([[-np.sin(y),np.cos(y),0],[-np.sin(x)*np.cos(y),-np.sin(x)*np.sin(y),np.cos(x)],[np.cos(x)*np.cos(y),np.cos(x)*np.sin(y),np.sin(x)]])
    return (xyz-xyz[0])@R.T
def main(q,m,out):
    out.mkdir(parents=True,exist_ok=True);qr=read(q/'query-report.json');mr=read(m/'map-report.json');assert qr['query']==mr['query']==Q and not qr['reference_downloaded']
    with (m/f'{Q}.csv').open() as f:ref=np.array([[float(r[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for r in csv.DictReader(f)])
    with (q/'gnss-observations.csv').open() as f:g=[r for r in csv.DictReader(f) if r['valid_cov']=='1']
    rows=[];seen=set()
    for r in g:
        tn=int(r['header_ns']);t=tn/1e9;i=np.searchsorted(ref[:,0],t)
        if tn in seen or i==0 or i==len(ref) or ref[i,0]-ref[i-1,0]>.15:continue
        seen.add(tn);f=(t-ref[i-1,0])/(ref[i,0]-ref[i-1,0]);p=(1-f)*ref[i-1,1:4]+f*ref[i,1:4]
        rows.append((tn,*p,*[float(r[k]) for k in ('lat','lon','alt')]))
    report=dict(stage='Map-4I-D07-join',query=Q,map_source=mr['map_source'],valid_cov_fixes=len(g),time_associated=len(rows),
        reference_bracket_max_s=.15,gnss_mode='standalone',map_enu_qualified=False,lever_arm_verified=False,reference_independent=False,
        alignment_use='evaluation-only',formal_accuracy=False,promotion=False)
    if len(rows)>=40:
        z=np.array(rows);x=z[:,1:4];y=enu(z[:,4:7]);n=max(20,int(.2*len(z)));xx=x[:n,:2];yy=y[:n,:2];xc=xx-xx.mean(0);yc=yy-yy.mean(0)
        U,_,V=np.linalg.svd(xc.T@yc);D=np.eye(2);D[-1,-1]=np.linalg.det(U@V);R=U@D@V
        t=yy.mean(0)-xx.mean(0)@R;v=float(np.mean(y[:n,2]-x[:n,2]))
        e=x[:,:2]@R+t-y[:,:2];dh=x[:,2]+v-y[:,2]
        report.update(prefix_fit_n=n,heldout_n=len(z)-n,prefix_horizontal_span_m=float(np.linalg.norm(np.ptp(xx,axis=0))),
            prefix_horizontal_residual_m=stat(np.linalg.norm(e[:n],axis=1)),heldout_horizontal_residual_m=stat(np.linalg.norm(e[n:],axis=1)),
            heldout_vertical_residual_m=stat(abs(dh[n:])),diagnostic_yaw_deg=float(np.degrees(np.arctan2(R[0,1],R[0,0]))))
    else:report['blocked_reason']='insufficient valid covariance-associated fixes'
    if (q/'smoke.json').exists():
        s=read(q/'smoke.json');report['native_lio_diagnostic']=s
        a=np.load(q/'estimate.npy');report['native_lio_quaternion_norm']=stat(np.linalg.norm(a[:,4:],axis=1))
    (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
