"""Replay arrival model at D01 surveyed epochs. No HF or online runtime is simulated."""
from score import (rows,read,local,pose,interpolate,transform,verify,digest,write,MODES,LOCK,HERE,rms)
from pathlib import Path
from decimal import Decimal
from bisect import bisect_right
import csv,sys,json,numpy as np

def run(raw,root,out):
    ref=read(raw/'survey.json')
    for f in ['control.csv','survey.json']:
        assert digest(raw/f)==LOCK['files'][f]['sha256']
    for a in ('query','source','full','full_native'):verify(raw/a,LOCK['inputs'][a])
    jobs=read(raw/'query/jobs.json')['jobs']
    release={int(j['source_ns']):int(j['release_ns']) for j in jobs}
    assert len(release)==566 and list(release)==sorted(release)
    U=np.array(ref['map_gravity_aligned_T_utm_map'])
    T0=np.linalg.inv(pose(read(raw/'full/georef.json')['enu_map']))@pose(read(raw/'full_native/motion-init.json')['enu_hf'])
    li=local(raw/'source/local.txt');times=list(li)
    truth=rows(raw/'control.csv')
    controls=[]
    for c in truth:
        t=int(Decimal(c['timestamp'])*10**9)
        actual=np.array([float(c[k]) for k in ['easting','northing','height']])
        center=interpolate(t,li,times)@np.array([-.073,-.023,-.172,1])
        def err(X,center=center,actual=actual):
            e=(U@X@center)[:3]-actual
            return (100*float(np.linalg.norm(e[:2])),100*float(e[2]))
        controls.append((c,t,err,err(T0)))
    def metrics(z):
        return dict(n=len(z),xy_rmse_cm=rms([a for a,b in z]),z_rmse_cm=rms([b for a,b in z]),max_xy_cm=max(a for a,b in z))
    def split(z):
        return {k:metrics([v for v,(c,*_) in zip(z,controls) if pred(c)]) for k,pred in [
            ('all',lambda c:True),('unseen',lambda c:c['point_id'] not in ref['map_fit_control_ids']),
            ('indoor',lambda c:c['env']=='indoor'),('outdoor',lambda c:c['env']=='outdoor'),
            ('transition',lambda c:c['env']=='transition')]}
    spec=read(HERE/'replay-request.json')
    history=[];res={}
    baseline=[z for _,_,_,z in controls]
    for m in MODES:
        cases=[]
        for rep in (1,2,3):
            directory=root/f'rep{rep}'
            receipt=read(directory/'receipt.json')
            assert receipt['binary_digest']==spec['binary_sha256']
            assert digest(directory/(m+'.csv'))==next(x['csv_sha256'] for x in receipt['methods'] if x['mode']==m)
            ds=rows(directory/(m+'.csv'))
            assert list(release)==[int(r['ns']) for r in ds]
            by_src=[];by_end=[];Xs=[];end=0;lat=[]
            for r in ds:
                s=int(r['ns'])
                end=max(release[s],end)+round(float(r['wall_ms'])*1e6)
                lat.append((end-s)/1e6)
                if int(r['accepted']):
                    by_src.append(s);by_end.append(end)
                    Xs.append(transform(r)@np.linalg.inv(li[s]))
            projected=[];ages=[];different=0
            for c,t,err,b in controls:
                i=bisect_right(by_end,t)-1
                assert i>=0 and by_src[i]<by_end[i]<=t
                age=(t-by_src[i])/1e9
                xy,z=err(Xs[i]);ages.append(age);projected.append((xy,z))
                different+=int(i!=bisect_right(by_src,t)-1)
                history.append(dict(mode=m,rep=rep,point=c['point_id'],env=c['env'],lio_xy_cm=b[0],lio_z_cm=b[1],
                    available_xy_cm=xy,available_z_cm=z,age_s=age,used_source_ns=by_src[i],modeled_delivery_ns=by_end[i]))
            cases.append(dict(rep=rep,metrics=split(projected),source_choice_changed=different,source_age_max_s=max(ages),
                         over_2s=sum(age>2 for age in ages),better_xy=sum(x[0]<b[0] for x,b in zip(projected,baseline)),
                         delivery_p95_ms=float(np.percentile(lat,95))))
        res[m]=cases
    write(out/'arrival_controls.csv',history)
    d=dict(model='one warm server. completion=max(release,previous completion)+measured wall time. Last available correction advected by LIO. Interpolated LIO sampled offline. No HF.',formal_accuracy=False,
           initial_gnss_then_local_lio=split(baseline),modes=res)
    (out/'arrival.json').write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':run(*map(Path,sys.argv[1:4]))
