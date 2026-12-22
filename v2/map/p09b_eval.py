"""Pair native registrations using exact source, seed, and release; no ground truth or graph feedback."""
import argparse,collections,csv,json,math,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_prepare import require,write
from p09b_prepare import read
def stat(a):
    if not a:return None
    return dict(n=len(a),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(np.max(a)))
def load_mode(root,mode):
    q=read(root/'qualification.json');s=read(root/'schedule.json')
    require(q['mode']==s['mode']==mode and q['fresh_registration'] and q['native_attempts_validated'] and not q['query_truth_read'] and not s['query_truth_read'] and not q['native_HF_feedback'],'native isolated replay')
    rows={x['source_ns']:x for x in s['rows']}
    require(len(rows)==len(s['rows'])==q['source_count'],'unique schedule')
    with (root/'native.csv').open() as f:n=list(csv.DictReader(f))
    native={x['source_ns']:x for x in n}
    require(len(native)==len(n)==q['attempts'] and set(native)=={k for k,v in rows.items() if v['reason']=='attempt'},'fresh per-attempt receipts')
    require(sum(int(x['accepted']) for x in n)==q['accepted'],'acceptance reconciliation')
    for k,v in native.items():
        require(int(v['target_raw_points'])==rows[k]['target_raw_points'],'native selected cardinality')
        require(all(math.isfinite(float(v[x])) for x in ('x','y','z','qx','qy','qz','qw','fit_ms','total_ms','overlap','rmse_m')),'finite native metrics')
    return q,rows,native
def pair(a,b,keys):
    require(len(keys)>0,'nonempty pair')
    both=[];lost=[];gained=[];dp=[];da=[];target=[];overlap=[];rmse=[]
    for k in keys:
        x,y=a[k],b[k];xa,ya=int(x['accepted']),int(y['accepted'])
        if xa and ya:
            both.append(k);dp.append(float(np.linalg.norm([float(x[z])-float(y[z]) for z in ('x','y','z')])))
            u,v=[Rotation.from_quat([float(t[z]) for z in ('qx','qy','qz','qw')]) for t in (x,y)]
            da.append(float(np.degrees((u.inv()*v).magnitude())));overlap.append(float(y['overlap'])-float(x['overlap']));rmse.append(float(y['rmse_m'])-float(x['rmse_m']))
        if xa and not ya:lost.append(k)
        if ya and not xa:gained.append(k)
        target.append(int(y['target_points'])/int(x['target_points']))
    return dict(paired=len(keys),reference_accepted=sum(int(a[k]['accepted']) for k in keys),candidate_accepted=sum(int(b[k]['accepted']) for k in keys),both_accepted=len(both),lost_reference_accepted=len(lost),gained_accepted=len(gained),lost_sources_ns=lost,gained_sources_ns=gained,position_disagreement_m=stat(dp),orientation_disagreement_deg=stat(da),active_voxel_point_fraction=stat(target),overlap_delta=stat(overlap),inlier_rmse_delta_m=stat(rmse))
def screen(p):
    # Engineering comparison only: matching agreement is not absolute accuracy.
    return bool(p['both_accepted'] and p['lost_reference_accepted']<=max(1,.05*p['reference_accepted']) and p['position_disagreement_m']['p95']<=.15 and p['orientation_disagreement_deg']['p95']<=2.)
def main(a):
    p=read(a.preflight);m=p['map'];modes={x:load_mode(getattr(a,x),x) for x in ('full','tiled','light')}
    qf,sf,nf=modes['full'];qt,st,nt=modes['tiled'];ql,sl,nl=modes['light']
    require(list(sf)==list(st)==list(sl) and len(sf)==p['query']['scheduled'],'common source tape')
    require(set(nf)==set(nt)==set(sf) and set(nl)<=set(nf),'native common population')
    for k in sf:
        for field in ('source_ns','seed_ns','release_ns','map_seed','scan','scan_sha256','quality_phase','latest_fixed_delivery_ns','center_tile'):
            require(sf[k][field]==st[k][field]==sl[k][field],'paired identity '+field)
        require(set(sl[k]['selected_tiles'])<=set(st[k]['selected_tiles']),'retained active tile subset')
        require((sl[k]['reason']=='gnss_good')==(sl[k]['quality_phase']=='fixed_good'),'quality switch')
        if k in nl:require(sl[k]['center_covered'] and sl[k]['quality_phase']!='fixed_good','causal activation')
    require(qf['physical_points']==qt['physical_points']==m['total_points'] and ql['physical_points']==m['light_points'] and qt['physical_pcd_count']==m['full_tiles'] and ql['physical_pcd_count']==m['retained_tiles'],'physical storage accounting')
    require(qf['physical_pcd_bytes']==m['full_pcd_bytes'] and qt['physical_pcd_bytes']==m['all_tile_bytes'] and ql['physical_pcd_bytes']==m['light_tile_bytes'],'physical bytes')
    tf=pair(nf,nt,list(nf));lf=pair(nf,nl,list(nl));lt=pair(nt,nl,list(nl))
    phases={}
    for phase in sorted({x['quality_phase'] for x in sf.values()}):
        keys=[k for k,v in sf.items() if v['quality_phase']==phase]
        phases[phase]=dict(scheduled=len(keys),light_attempts=sum(k in nl for k in keys),light_accepted=sum(int(nl[k]['accepted']) for k in keys if k in nl),full_accepted=sum(int(nf[k]['accepted']) for k in keys),light_skips=dict(collections.Counter(sl[k]['reason'] for k in keys if k not in nl)))
    result=dict(experiment_id=p['experiment_id'],comparison_qualified=True,physical_map=m,modes={k:v[0] for k,v in modes.items()},tiled_vs_full=tf,light_vs_full_same_eligible=lf,light_vs_tiled_same_eligible=lt,quality_phase_breakdown=phases,diagnostic_screens=dict(tiled_vs_full=screen(tf),light_vs_full=screen(lf),light_vs_tiled=screen(lt),criteria='lost <= max(1,5% reference accepted); paired accepted pose disagreement p95 <= .15 m and <=2 deg; diagnostic only'),query_truth_read=False,absolute_accuracy_qualified=False,native_HF_feedback=False,real_time_qualified=False,promotion=False)
    a.out.mkdir(parents=True,exist_ok=True);write(a.out/'qualification.json',result)
    print(json.dumps(result),flush=True)
if __name__=='__main__':
    a=argparse.ArgumentParser()
    for x in ('preflight','full','tiled','light','out'):a.add_argument('--'+x,type=pathlib.Path,required=True)
    main(a.parse_args())
