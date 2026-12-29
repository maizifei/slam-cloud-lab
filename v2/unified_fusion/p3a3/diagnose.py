"""Reference-blind standalone GNSS/LIO motion consistency experiment (offline only).
Frozen thresholds are hypotheses, not a product gate; no alignment or reference in scoring.
"""
import csv,json,math,sqlite3,struct,sys
from pathlib import Path
import numpy as np
import importlib.util
spec=importlib.util.spec_from_file_location('p3a2_diagnostic',Path(__file__).resolve().parents[1]/'p3a2/diagnose.py')
a2=importlib.util.module_from_spec(spec);spec.loader.exec_module(a2)
enu,interp,fit,stat=a2.enu,a2.interp,a2.fit,a2.stat

def fixes(root):
    db,= (root/'full').glob('*.db3')
    rows=[]
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        for rec,b in c.execute("SELECT m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/rtk/fixed' ORDER BY m.timestamp"):
            assert b[:4]==b'\0\1\0\0'
            sec,ns,n=struct.unpack_from('<iII',b,4); assert 0<=ns<10**9 and n>0
            i=16+n;assert b[i-1]==0
            status=struct.unpack_from('<b',b,i)[0];i+=1;i+=(-(i-4))%2
            service=struct.unpack_from('<H',b,i)[0];i+=2;i+=(-(i-4))%8
            vals=struct.unpack_from('<12dB',b,i);assert i+97==len(b)
            rows.append([sec+ns/1e9,rec/1e9,status,service,*vals])
    a=np.asarray(rows);assert len(a)>100 and np.all(np.diff(a[:,0])>0) and np.all(np.isfinite(a))
    return a

def score(t,g,sigma,valid,lio,record):
    # Strictly past LIO epochs: no interpolation to a future pose or reference-based alignment.
    ix=np.searchsorted(lio[:,0],t,side='right')-1;ix=np.maximum(ix,0)
    loo=lio[ix,1:4];age=t-lio[ix,0];support=(age>=0)&(age<=.20)
    rows=[]
    for i,now in enumerate(t):
        row=dict(timestamp=float(now),status_valid=bool(valid[i]),lio_age_s=float(age[i]),record_minus_header_s=float(record[i]-now),windows={})
        for w in (1,5,10):
            k=int(np.searchsorted(t,now-w,side='left'))
            choices=[j for j in (k-1,k) if 0<=j<i]
            if not choices:continue
            j=min(choices,key=lambda j:abs(now-w-t[j]))
            if not(valid[i] and valid[j] and support[i] and support[j]) or abs(now-t[j]-w)>.35:continue
            dg=float(np.linalg.norm(g[i]-g[j]));dl=float(np.linalg.norm(loo[i]-loo[j]))
            # Conservative endpoint covariance proxy: assumes independent fixes, not statistical NIS.
            u=float(np.linalg.norm(np.hypot(sigma[i],sigma[j])))
            err=abs(dg-dl);row['windows'][str(w)]=dict(anchor_t=float(t[j]),gnss_displacement_m=dg,lio_displacement_m=dl,abs_difference_m=err,cov_proxy_m=u,score=err/max(u,1.))
        # Both short and long baseline tests must have support; no admission when unobservable.
        v=row['windows']
        row['candidate']='unobservable' if len(v)<3 else ('reject' if any(z['abs_difference_m']>max(3.,3*z['cov_proxy_m']) for z in v.values()) else 'consistent_not_qualified')
        rows.append(row)
    return rows

def selftest():
    t=np.arange(30.,dtype=float);g=np.column_stack((t,np.zeros((len(t),2))));l=np.column_stack((t,g));s=np.ones((len(t),3))*.1
    good=score(t,g,s,np.ones(len(t),bool),l,t)
    assert all(z['candidate']=='consistent_not_qualified' for z in good[10:])
    spike=g.copy();spike[15,0]+=50
    bad=score(t,spike,s,np.ones(len(t),bool),l,t)
    assert bad[15]['candidate']=='reject'
    inflated=score(t,spike,np.ones_like(s)*100,np.ones(len(t),bool),l,t)
    assert inflated[15]['candidate']=='consistent_not_qualified' # documented weakness
    assert score(t,g,s,np.ones(len(t),bool),l,t)[0]['candidate']=='unobservable'
    # Future samples cannot change past decisions; no fit or reference in score.
    assert bad[:15]==good[:15]
    return dict(clean_pass=True,spike_rejected=True,large_covariance_masks_spike=True,future_invariant=True)

def main(tape,out):
    tape=Path(tape);out=Path(out);out.mkdir(parents=True,exist_ok=True)
    a=fixes(tape);t=a[:,0];g=enu(a)
    cov=a[:,7:16].reshape(-1,3,3);diag=np.diagonal(cov,axis1=1,axis2=2)
    valid=(a[:,2]>=0)&(a[:,16]>0)&(np.abs(a[:,4])<=90)&(np.abs(a[:,5])<=180)&(np.max(abs(cov-cov.transpose(0,2,1)),axis=(1,2))<1e-8)&(np.linalg.eigvalsh(cov).min(1)>0)
    lio=np.loadtxt(tape/'native_lio.tum');assert np.all(np.diff(lio[:,0])>0)
    rows=score(t,g,np.sqrt(np.maximum(diag,0.)),valid,lio,a[:,1])
    frozen=out/'reference-blind-scores.json';frozen.write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
    import hashlib
    scorehash=hashlib.sha256(frozen.read_bytes()).hexdigest()
    # Evaluation only, after the score file is sealed. Source independence/CRS/lever remain unverified.
    with (tape/'private-reference.csv').open() as f: ref=np.array([[float(z[k]) for k in ('timestamp','x','y','z')] for z in csv.DictReader(f)])
    r,ok=interp(ref,t);lv,ok2=interp(lio,t)
    early=(t<=t[0]+90)&valid&ok&ok2
    holdout=(t>t[0]+90)&valid&ok&ok2
    # Do not move the predeclared early-fit window or relax status/covariance
    # admission to force a registration. Scoring is valid independently of
    # the optional reference diagnostic. Retain explicit unavailable evidence.
    fit_available=bool(early.sum()>15)
    err=None
    if fit_available:
        R,b=fit(g[early],r[early]);err=np.linalg.norm(g@R+b-r,axis=1)
    common=valid&ok&ok2
    reference_protocol=dict(window_s=90,minimum_training_n=16,training_n=int(early.sum()),
        later_common_n=int(holdout.sum()),common_n=int(common.sum()),fit_available=fit_available,
        first_valid_elapsed_s=float(t[valid][0]-t[0]) if valid.any() else None,
        first_common_elapsed_s=float(t[common][0]-t[0]) if common.any() else None,
        reason='diagnostic_fit_only' if fit_available else 'insufficient_valid_early_common_epochs',
        moved_window=False,validity_relaxed=False)
    report=dict(stage='P3-A3',reference_blind_scores_sha256=scorehash,epoch_count=len(t),valid_cov_status=int(valid.sum()),synthetic_controls=selftest(),hypothesis_only=True,source_admitted=False,formal_accuracy_admission=False,reference_independence_verified=False,crs_verified=False,physical_lever_verified=False,recorded_lio_not_live=True,reference_protocol=reference_protocol,windows={},holdout={})
    for w in ('1','5','10'):
        v=[z['windows'][w] for z in rows if w in z['windows']]
        assert len(v)>50 # unchanged window evidence requirement
        report['windows'][w]={k:stat([z[k] for z in v]) for k in ('gnss_displacement_m','lio_displacement_m','abs_difference_m','cov_proxy_m','score')}
    for mode in ('unobservable','reject','consistent_not_qualified'):
        sel=np.array([z['candidate']==mode for z in rows]);h=sel&holdout
        report['holdout'][mode]=dict(all_epochs=int(sel.sum()),holdout_n=int(h.sum()),diagnostic_reference_error_m=stat(err[h]) if fit_available and h.any() else None)
    assert hashlib.sha256(frozen.read_bytes()).hexdigest()==scorehash
    (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2))
if __name__=='__main__':main(*sys.argv[1:])
