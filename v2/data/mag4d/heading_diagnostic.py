"""Causal prefix motion-heading diagnostic, not HF runtime."""
import sys,json
from pathlib import Path
import numpy as np
from geodesy import project
def fit(x,y,w):
    w=w/w.sum();a=(x*w[:,None]).sum(0);b=(y*w[:,None]).sum(0)
    u=x-a;v=y-b
    yaw=np.arctan2(np.sum(w*(u[:,0]*v[:,1]-u[:,1]*v[:,0])),np.sum(w*np.sum(u*v,axis=1)))
    r=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
    residual=np.linalg.norm(u@r.T-v,axis=1)
    return yaw,float(np.sqrt(np.sum(w*residual**2)))
def main():
    obs=json.loads(Path(sys.argv[1]).read_text());a=np.load('/tmp/mag4d-estimate.npy')
    cfg=json.loads(Path(__file__).with_name('hf-candidate.json').read_text())['initialize']
    origin=obs[0]['lla_deg_m'];x=[];y=[];sig=[];times=[];first=None;eligible=0
    for o in obs:
        t=o['stamp_ns']/1e9;j=np.searchsorted(a[:,0],t)
        if j==0 or j==len(a) or a[j,0]-a[j-1,0]>.15:continue
        alpha=(t-a[j-1,0])/(a[j,0]-a[j-1,0])
        p,c=project(o,origin)
        x.append((1-alpha)*a[j-1,1:3]+alpha*a[j,1:3]);y.append(p[:2]);sig.append(np.sqrt(np.max(np.linalg.eigvalsh(c[:2,:2]))));times.append(t)
        if len(x)<cfg['minimum_samples']:continue
        X,Y,S=np.asarray(x),np.asarray(y),np.asarray(sig)
        span=np.linalg.norm(np.ptp(Y,axis=0))
        if span<cfg['minimum_horizontal_span_m'] or span/np.median(S)<cfg['minimum_span_to_median_sigma']:continue
        eligible+=1;w=1/S**2
        yaw,rmse=fit(X,Y,w);mid=len(X)//2
        if min(np.linalg.norm(np.ptp(X[:mid],axis=0)),np.linalg.norm(np.ptp(X[mid:],axis=0)))<10:continue
        y1,_=fit(X[:mid],Y[:mid],w[:mid]);y2,_=fit(X[mid:],Y[mid:],w[mid:])
        diff=abs(np.rad2deg(np.arctan2(np.sin(y1-y2),np.cos(y1-y2))))
        if diff<=cfg['max_subwindow_yaw_difference_deg'] and rmse<=2*np.median(S):
            first=dict(samples=len(X),elapsed_s=t-obs[0]['stamp_ns']/1e9,yaw_deg=float(np.rad2deg(yaw)),subwindow_difference_deg=float(diff),weighted_rmse_m=rmse,median_sigma_m=float(np.median(S)),decision_available_at_s=float(a[j,0]-obs[0]['stamp_ns']/1e9));break
    result=dict(candidate_lock=first,paired_prefix_count=len(x),eligible_prefixes=eligible,reference_used=False,zero_lever_arm_assumed=True,hf_runtime_verified=False,promotion=False)
    Path(sys.argv[2]).write_text(json.dumps(result,indent=2));print(json.dumps(result))
if __name__=='__main__':main()
