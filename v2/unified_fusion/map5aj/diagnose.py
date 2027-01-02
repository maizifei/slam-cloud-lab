"""Raw antenna consistency and official reference diagnostic, not calibration or formal score."""
import sys,tempfile,math,json
from decimal import Decimal
from pathlib import Path
import numpy as np
import source_qual as S
H=Path(__file__).resolve().parent
def ecef(lla):
    lat,lon=np.deg2rad(lla[:2]);h=lla[2];a=6378137.;e=6.6943799901413165e-3;N=a/np.sqrt(1-e*np.sin(lat)**2)
    return np.array([(N+h)*np.cos(lat)*np.cos(lon),(N+h)*np.cos(lat)*np.sin(lon),(N*(1-e)+h)*np.sin(lat)])
def enu(lla,origin):
    lat,lon=np.deg2rad(origin[:2]);R=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
    return R@(ecef(lla)-ecef(origin))
def fit(x,y):
    a=x[:,:2]-x[:,:2].mean(0);b=y[:,:2]-y[:,:2].mean(0)
    theta=math.atan2(float(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0])),float(np.sum(a*b)))
    c,s=math.cos(theta),math.sin(theta);R=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    return R,y.mean(0)-R@x.mean(0)
def score(e):
    return dict(n=len(e),rms_m=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))),horizontal_rms_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical_rms_m=float(np.sqrt(np.mean(e[:,2]**2))),p95_m=float(np.percentile(np.linalg.norm(e,axis=1),95)))
def run(seq,inventory,qualified,out):
    out.mkdir(exist_ok=True);q=dict(stage='inputs',sequence=seq,formal_accuracy=False,reference_independence_verified=False,calibrated_heading_available=False,promotion=False)
    try:
        lock=S.R.read(H/'INPUT_LOCK.json')[('map5AG' if seq=='ugv_parking00' else 'map5AC')+'-FPV2-'+seq+'-native-qualified'];S.R.meta(lock);S.R.tree(lock,qualified)
        rows=S.lock_inv('FPV2',inventory);fix=S.R.read(qualified/'gnss-rows.json')
        sources={k:[r for r in v if r['valid_covariance_and_status']] for k,v in fix.items()}
        left=sources['/3dm_ins/gnss_left/fix'];right=sources['/3dm_ins/gnss_right/fix']
        lla=lambda r:np.array([r['latitude'],r['longitude'],r['altitude']])
        org=lla(right[0]);rt=np.array([r['header_ns'] for r in right],np.int64);rv=np.array([enu(lla(r),org) for r in right])
        lv=np.array([enu(lla(r),org) for r in left]);lt=np.array([r['header_ns'] for r in left],np.int64)
        assert np.all(np.diff(lt)>0) and np.all(np.diff(rt)>0)
        def pct(x):return np.percentile(x,[0,5,50,95,100]).tolist() if len(x) else None
        nearest=[];used=set()
        for i,t in enumerate(lt):
            j=int(np.searchsorted(rt,t));cand=[k for k in (j-1,j) if 0<=k<len(rt)]
            if not cand:continue
            k=min(cand,key=lambda z:abs(int(rt[z])-int(t)))
            if k not in used:nearest.append((i,k));used.add(k)
        diffs=np.array([int(rt[k])-int(lt[i]) for i,k in nearest],np.int64)
        cohorts={}
        for ms in (30,100):
            pairs=[(i,k) for i,k in nearest if abs(int(rt[k])-int(lt[i]))<=ms*1000000]
            d=np.array([rv[k]-lv[i] for i,k in pairs]).reshape(-1,3)
            cohorts[str(ms)+'ms']=dict(matched=len(d),baseline_3d_percentiles_m=pct(np.linalg.norm(d,axis=1)),baseline_horizontal_percentiles_m=pct(np.linalg.norm(d[:,:2],axis=1)),vertical_difference_percentiles_m=pct(d[:,2]))
        # Interpolation is diagnostic only, never used as a heading observation.
        interp=[];speed=[]
        for i,t in enumerate(lt):
            j=int(np.searchsorted(rt,t))
            if 0<j<len(rt) and max(int(t)-int(rt[j-1]),int(rt[j])-int(t))<=650000000:
                dt=int(rt[j])-int(rt[j-1]);f=(int(t)-int(rt[j-1]))/dt
                interp.append((1-f)*rv[j-1]+f*rv[j]-lv[i]);speed.append(np.linalg.norm(rv[j,:2]-rv[j-1,:2])/(dt/1e9))
        d=np.array(interp).reshape(-1,3);stationary=d[np.array(speed)<=.3]
        q['dual_antenna']=dict(nearest_unique_pairs=len(nearest),signed_right_minus_left_ms_percentiles=pct(diffs/1e6),direct_pair_cohorts=cohorts,native_30ms_gate_pass=cohorts['30ms']['matched']>=max(10,.8*min(len(lt),len(rt))),interpolation=dict(n=len(d),baseline_3d_percentiles_m=pct(np.linalg.norm(d,axis=1)),baseline_horizontal_percentiles_m=pct(np.linalg.norm(d[:,:2],axis=1)),low_reported_speed_n=len(stationary),low_speed_baseline_3d_percentiles_m=pct(np.linalg.norm(stationary,axis=1))),baseline_is_not_calibration=True,interpolation_not_synchronous_measurement=True,heading_factor_admitted=False)
        q['stage']='antenna_consistency';S.R.write(out/'report.json',q)
        with tempfile.TemporaryDirectory() as td:
            tmp=Path(td);drive=S.Drive(tmp,S.FP);ref=out/'official-reference.tum';q['reference_receipt']=drive.fetch(S.unique(rows,'groundtruth/traj/'+seq+'.txt'),ref,180)
        data=[s.split() for s in ref.read_text().splitlines() if s.strip() and not s.strip().startswith('#')]
        assert len(data)>10 and all(len(x)==8 for x in data)
        t=np.array([int(Decimal(x[0])*10**9) for x in data],np.int64);v=np.array([x[1:4] for x in data],float);assert np.all(np.diff(t)>0) and np.isfinite(v).all()
        q['reference_rows']=len(t);q['reference_span_s']=float((t[-1]-t[0])/1e9)
        results={}
        for topic,s in sources.items():
            coords=[]
            for r in s:
                h=r['header_ns'];i=int(np.searchsorted(t,h))
                if 0<i<len(t) and max(h-int(t[i-1]),int(t[i])-h)<=200_000_000:
                    f=(h-int(t[i-1]))/int(t[i]-t[i-1]);coords.append((h,(1-f)*v[i-1]+f*v[i],enu(lla(r),org),r['horizontal_sigma_m']))
            res=dict(matched=len(coords));results[topic]=res
            if len(coords)<30:continue
            lo,hi=coords[0][0],coords[-1][0];a=[x for x in coords if x[0]<=lo+.30*(hi-lo) and x[3]<=1.];b=[x for x in coords if x[0]>=lo+.40*(hi-lo)]
            res.update(train_n=len(a),heldout_n=len(b))
            if len(a)<10 or len(b)<10:continue
            x,y=np.array([x[1] for x in a]),np.array([x[2] for x in a]);span=float(np.max(np.linalg.norm(x-x[0],axis=1)));res['train_span_m']=span
            if span<5:continue
            R,p=fit(x,y);res.update(train=score(x@R.T+p-y),heldout=score(np.array([x[1] for x in b])@R.T+p-np.array([x[2] for x in b])),rotation_reference_to_enu=R.tolist(),translation_reference_to_enu=p.tolist())
        q.update(stage='completed',reference_diagnostic=results,ENU_origin_lla=org.tolist(),early_fit_heldout_only=True,not_for_fusion_input=True,all_GNSS_source_verified=True)
    finally:S.R.write(out/'report.json',q);print(json.dumps(q,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
