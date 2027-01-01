"""Post-replay independent survey score plus actual factor availability.
Do not conflate attempted map observations with buffered factors.
"""
import sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
from score import score as baseline_score,read,write,tr,ns
A='/map/prior_anchor';M='/map/prior_pose'
def actual(root,r,ga,gb):
    d=root/'arm/run';input=read(root/'arm/input.json')
    epochs=input.get(M,{}).get('header_ns',[])
    dec=d/'map_prior_decisions.csv';accepted=[];reasons={}
    if M in input:
        assert dec.exists();rows=list(csv.DictReader(dec.open()))
        e=np.array(epochs,np.int64);assert len(rows)==len(e)
        matched=set()
        for row in rows:
            t=ns(row['epoch']);i=int(np.searchsorted(e,t));j=min((k for k in (i-1,i) if 0<=k<len(e)),key=lambda k: abs(int(e[k])-t))
            assert abs(int(e[j])-t)<=1000 and j not in matched;matched.add(j)
            k=row['event'];reasons[k]=reasons.get(k,0)+1
            if k=='submit':accepted.append(int(e[j]))
        assert len(matched)==len(e) and len(accepted)==r.get('map_count',r.get('map_factors'))
    else:assert not dec.exists()
    accepted.sort()
    t,P=tr(d/'hf_local.tum');step=np.linalg.norm(np.diff(P[:,:3],axis=0),axis=1);inside=(t[1:]>ga)&(t[1:]<gb);after=(t[1:]>=gb)&(t[1:]<=gb+5_000_000_000)
    return dict(map_input_count=len(epochs),map_actual_factors=len(accepted),map_input_inside_fixed_gap=sum(ga<x<gb for x in epochs),map_actual_inside_fixed_gap=sum(ga<x<gb for x in accepted),map_actual_source_epochs_ns=accepted,map_decisions=reasons,first_map_factor_ns=accepted[0] if accepted else None,last_map_factor_ns=accepted[-1] if accepted else None,graph_factors=r.get('actual_factors',dict(LioAbsolute=r.get('lio_factors'),MapAbsolute=r.get('map_factors'),GNSS_fixed=r.get('gnss_factors'))),max_output_gap_s=float(np.diff(t).max()/1e9),max_world_step_m=float(step.max()),max_world_step_inside_gap_m=float(step[inside].max()) if inside.any() else None,max_world_step_first5s_after_gap_m=float(step[after].max()) if after.any() else None)
def run(prior,m,official,intake,out,*new):
    baseline_score(prior,m,official,intake,out,*new)
    p=out/'report.json';r=read(p);ga,gb=r['largest_fixed_gap_ns'];metrics={'M-recorded':actual(m,read(m/'report.json'),ga,gb)}
    regress=None
    for root in new:
        a=read(root/'report.json')
        if a['stage']=='Map-4V-M-recorded':
            dense=(root/'arm/dense-source.json').exists();name='M-dense' if dense else 'M-rebuilt-adapter'
        else:name=a['arm']+('-dense' if a.get('dense_map') else '')
        metrics[name]=actual(root,a,ga,gb)
        if name=='M-rebuilt-adapter':
            t,x=tr(m/'arm/run/hf_local.tum');u,y=tr(root/'arm/run/hf_local.tum');common,ii,jj=np.intersect1d(t,u,return_indices=True)
            dp=np.linalg.norm(x[ii,:3]-y[jj,:3],axis=1);dr=(Rotation.from_quat(x[ii,3:]).inv()*Rotation.from_quat(y[jj,3:])).magnitude()
            regress=dict(common_epoch_count=len(common),old_count=len(t),new_count=len(u),max_position_difference_m=float(dp.max()),max_rotation_difference_rad=float(dr.max()),raw_input_fingerprints_exact=read(m/'arm/input.json')==read(root/'arm/input.json'))
    r.update(stage='Map-4W-R1-independent-accuracy-and-actual-map-availability',runtime_observation_metrics=metrics,sparse_M_candidate_regression=regress,legacy_during_map_observations_mask='original sparse M observation interval; dense actual map windows separately recorded',formal_accuracy=False,promotion=False)
    write(p,r);print({k:v for k,v in metrics.items() if k!='map_actual_source_epochs_ns'},flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
