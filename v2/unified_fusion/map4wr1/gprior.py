"""Full-span query coverage at fixed 5s time grid + original 47 roster.
Single-frame unchanged independent split guard. Optional *past* accepted
map-to-odom transform feedback only; not HF feedback or online timing.
"""
import sys,collections
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4v'))
from map_shadow import verify_tape,scan_rows,pcd,sha,read,write,GuardModels,solve_guard,split,support,g,mat,change,fixed_frame
def probe(policy,query,prefix,batch,reference,out,gnss=None):
    qm=verify_tape(query,'stadtgarten_seq2');old=read(prefix/'report.json');b=read(batch/'report.json');ref=read(reference/'report.json')
    assert policy in ('fixed','feedback','g-prior') and ref['map_sha256']==b['map_sha256']==sha(batch/'map.pcd') and ref['query_manifest_sha256']==old['query_manifest_sha256']==sha(query/'source-manifest.json')
    assert ref['source_report_sha256']==sha(batch/'report.json') and b['survey_gate_only'] and not b['query_data_used'] and ref['no_query_survey'] and ref['same_47_epochs']
    F=np.array(old['query_seed']['T_target_map']);available=old['query_seed_available_ns'];arr=scan_rows(query);epochs=np.array([t for _,t,_ in arr],np.int64)
    original={r['source_ns'] for r in old['rows']}
    i=np.searchsorted(epochs,np.arange(available+1,epochs[-1]+1,5_000_000_000,dtype=np.int64));chosen=sorted(set(epochs[i[i<len(epochs)]].tolist())|original)
    assert all(t>available for t in chosen) and len(chosen)>150
    ix={t:k for k,(_,t,_) in enumerate(arr)};model=GuardModels(batch/'map.pcd');A=F.copy();rows=[];last=None
    if policy=='g-prior':
        from audit import tr
        from georef import load_track,interp
        assert gnss is not None;gr=read(gnss/'report.json');assert gr['source_manifest_sha256']==sha(query/'source-manifest.json') and gr['map_factors']==0 and gr['gnss_mechanism_pass']
        f=fixed_frame(gnss);assert f['lock_ns']<available
        ht,hp=tr(gnss/'arm/run/hf_local.tum');lt,lp=load_track(query/'local.txt')
        G=change(np.array(f['origin']),np.array(b['origin_lat_lon_h']))@f['T']
        # Strictly earlier actual published HF pose (at least 50 ms earlier)
        # propagated with past/current query LIO, no future HF state or truth.

    for t in chosen:
        p,tt,v=arr[ix[t]];T=mat(v);seed=A@T;prior_ns=None
        if policy=='g-prior':
            j=int(np.searchsorted(ht,t-50_000_000,side='right')-1);assert j>=0 and ht[j]<t
            upper=int(np.searchsorted(lt,t,side='right'));assert lt[upper-1]==t
            # A natural LIO source-epoch gap can make the latest HF pose
            # unassociated. Use the most recent valid past bracket <=1 s old.
            while j>=0 and t-int(ht[j])<=1_000_000_000:
                # Guard before calling SciPy: Slerp(empty) differs between
                # SciPy builds. A missing bracket is not a matcher failure.
                epoch=int(ht[j]);k=int(np.searchsorted(lt[:upper],epoch))
                valid=(k<upper and int(lt[k])==epoch) or (
                    0<k<upper and epoch-int(lt[k-1])<=100_000_000 and int(lt[k])-epoch<=100_000_000)
                if valid:
                    ii,x0,R0=interp(lt[:upper],lp[:upper],np.array([epoch],np.int64))
                    assert len(ii)==1
                    break
                j-=1
            if j<0 or t-int(ht[j])>1_000_000_000:
                rows.append(dict(source_ns=int(t),original_roster=t in original,seed_from_accepted_ns=None,gnss_HF_prior_ns=None,decision=dict(reason='prior_unavailable'),independent_split_pass=False,split=None))
                continue
            prior_ns=int(ht[j]);seed=G@mat(hp[j])@np.linalg.inv(mat(np.r_[x0[0],R0.as_quat()[0]]))@T
        x=pcd(p);s=support(model.base,g.ds(x),seed)
        V,d=solve_guard(model,x,seed);check=split(model.model if d['route']=='MS-fallback' else model.base,x,seed) if V is not None else None
        accept=bool(V is not None and check['passed'])
        row=dict(source_ns=int(t),original_roster=t in original,seed_from_accepted_ns=last,gnss_HF_prior_ns=prior_ns,seed_support=s,decision=d,independent_split_pass=accept,split=check)
        if accept:
            row['T_map_imu']=V.tolist()
            if policy=='feedback':A=V@np.linalg.inv(T);last=int(t)
        rows.append(row)
    # Same exact roster for either policy. No control coordinates or GNSS after prefix.
    ts=np.array([r['source_ns'] for r in rows],np.int64);ok=np.array([r['independent_split_pass'] for r in rows])
    if policy=='fixed':
        rr={r['source_ns']:r['independent_split_pass'] for r in rows};assert all(rr[x['source_ns']]==x['independent_split_pass'] for x in ref['accumulation']['1']['rows'])
    from map_shadow import sidecar
    ft,v=sidecar(query/'gnss_sidecar.txt');fix=ft[v[:,3]==4];k=int(np.argmax(np.diff(fix)));a,bg=fix[k:k+2]
    # GNSS sidecar used for retrospective stratification only, never seed update.
    masks={'full':np.ones(len(ts),bool),'before_longest_fixed_gap':ts<=a,'inside_longest_fixed_gap':(ts>a)&(ts<bg),'after_longest_fixed_gap':ts>=bg}
    summary={k:dict(attempts=int(m.sum()),split_pass=int((m&ok).sum()),rate=float((m&ok).sum()/m.sum()) if m.any() else None) for k,m in masks.items()}
    qualified=ts[ok];gaps=np.diff(np.r_[available,qualified,epochs[-1]])
    out.mkdir(parents=True,exist_ok=True);r=dict(stage='Map-4W-R1-full-span-causal-geometry-shadow',policy=policy,source_map_mode=b['mode'],map_sha256=sha(batch/'map.pcd'),query_manifest_sha256=sha(query/'source-manifest.json'),same_roster_sha256=__import__('hashlib').sha256(ts.tobytes()).hexdigest(),summary=summary,largest_fixed_gap_ns=[int(a),int(bg)],first_accepted_ns=int(qualified[0]) if len(qualified) else None,last_accepted_ns=int(qualified[-1]) if len(qualified) else None,max_unobserved_span_s=float(gaps.max()/1e9),reason_counts=dict(collections.Counter(x['decision']['reason'] for x in rows)),rows=rows,no_query_survey=True,no_future_data=True,no_live_timing_claim=True,HF_prior_shadow=policy=='g-prior',no_map_factor_feedback_to_HF=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',r);print({k:v for k,v in r.items() if k!='rows'},flush=True)
if __name__=='__main__':probe(sys.argv[1],*map(Path,sys.argv[2:]))
