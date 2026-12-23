"""Post-run motion residual and GNSS admission context on original C2-A trajectories."""
import argparse,csv,pathlib,json,sys,zipfile
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
import yaml
HERE=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'map'))
from c0b3c2_prepare import get,require,write
SPECS={
 'rtk-slam':{'id':17563501385,'sha256':'747bb3ddcd8570e4dd75163bd7290a21ea454e18be89913297cdc0dd61d33a43'},
 'msn-de':{'id':17563792223,'sha256':'993492434c509587fd23a3924c6266bf816af7bed5538807ef1aaf7e618fcd4c'},
 'i2nav-robot':{'id':17562402920,'sha256':'72740e6c40669f47746d842848fd2fd9437621150e4a5adbfc1ff349d0f23bda'}}
def audit(z,k):
    import io
    prefix='i2nav-b2/' if k=='i2nav-robot' else 'evidence/native/C00/'
    def txt(n):return z.read(prefix+n).decode()
    def arr(n):return np.loadtxt(io.StringIO(txt(n)))
    l=arr('lio_local.tum');h=arr('traj_online.txt');params=yaml.safe_load(txt('adapter_params.yaml'))['/rtk_hf_estimator']['ros__parameters']['adapter'];lever=np.array(params['base'])
    t=h[:,0];i=np.searchsorted(l[:,0],t);i=np.clip(i,1,len(l)-1);m=(t>=l[0,0])&(t<=l[-1,0])&(np.maximum(t-l[i-1,0],l[i,0]-t)<=.15)
    inds=np.flatnonzero(m);t=t[inds];h=h[inds];lp=np.column_stack([np.interp(t,l[:,0],l[:,j]) for j in (1,2,3)]);lr=Slerp(l[:,0]-l[0,0],Rotation.from_quat(l[:,4:8]))(t-l[0,0]);lp+=lr.apply(lever)
    hr=Rotation.from_quat(h[:,4:8]);valid=np.diff(inds)==1;d=h[1:,1:4]-h[:-1,1:4];proxy=(hr[:-1]*lr[:-1].inv()).apply(np.diff(lp,axis=0));r=np.linalg.norm(d-proxy,axis=1);speed=np.linalg.norm(d,axis=1);idx=np.flatnonzero(valid);top=idx[np.argsort(r[idx])[-5:][::-1]]
    try:
        quality=list(csv.DictReader(io.StringIO(txt('gnss_quality.csv'))));qt=np.array([float(x['timestamp']) for x in quality])
    except (KeyError,ValueError):quality=[];qt=np.array([])
    out=[]
    for j in top:
        u=float(t[j+1]);near=[]
        for x,ts in zip(quality,qt):
            if abs(ts-u)<=2:
                near.append({key:x.get(key) for key in ('timestamp','state','reason','accepted','sigma_scale','residual_m')})
        out.append(dict(stamp=u,step_m=float(speed[j]),lio_motion_m=float(np.linalg.norm(proxy[j])),residual_m=float(r[j]),delta_t_s=float(t[j+1]-t[j]),gnss_quality_events_within_2s=near))
    return dict(dataset=k,paired_adjacent_steps=len(idx),residual_rmse_m=float(np.sqrt(np.mean(r[idx]**2))),residual_p99_m=float(np.percentile(r[idx],99)),max_raw_step_m=float(speed[idx].max()),max_residual_m=float(r[idx].max()),top=out,note='offline motion proxy from same-time base-centred LIO, not exact graph correction; GNSS temporal association not proof of causation')
def run(cache,out):
    cache.mkdir(parents=True,exist_ok=True);out.mkdir(parents=True,exist_ok=True);q={}
    req=json.loads((HERE/'request.json').read_text());summary=HERE.parent/'c2/c2a-ci-summary.json'
    with zipfile.ZipFile(get(req['c2a_summary'],cache)) as z:require(z.read('summary.json')==summary.read_bytes(),'C2A persisted summary identity')
    for k,s in SPECS.items():
        with zipfile.ZipFile(get(s,cache)) as z:q[k]=audit(z,k)
    write(out/'jump-audit.json',dict(results=q,artifact_locks=SPECS,promotion=False))
    print({k:{x:v[x] for x in ('max_raw_step_m','max_residual_m','residual_p99_m')} for k,v in q.items()})
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--cache',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);a=p.parse_args();run(a.cache,a.out)
