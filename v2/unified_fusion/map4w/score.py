"""Independent sparse survey scoring, after replay. No fitted truth transform.
Common post-anchor controls only; archive old 19-control scores separately.
"""
import sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4u'))
from audit import tr,eval_track,BASE,metric,ns,read,write,sha
def score(prior,m,official,intake,out,*new):
    c=read(H/'CONTRACT.json');old=read(prior/'report.json');r=read(m/'report.json');meta=read(intake/'report.json')
    assert sha(official)==old['official_query_sha256']==meta['survey']['official_hashes']['stadtgarten_seq2']
    assert old['common_control_count']==19 and r['source_map_sha256']==c['source_map_sha256'] and r['common_input']=={k:c['shared_fingerprints'][k] for k in ('/livox/imu','/lio/odom')}
    rows=list(csv.DictReader(official.open()));times=np.array([ns(a['timestamp']) for a in rows],np.int64);truth=np.array([[float(a[k]) for k in ('easting','northing','height')] for a in rows])
    idx={x['point_id']:i for i,x in enumerate(rows)};arms={}
    for n,v in old['arms'].items():
        arms[n]={idx[x['point_id']]:np.array(x['enu_utm_xyz']) for x in v['points']}
        for x in v['points']:assert np.max(abs(np.array(x['enu_utm_xyz'])-truth[idx[x['point_id']]]-np.array(x['error_m'])))<1e-8
    def measured(name,path,r,field):
        t,P=tr(path/'arm/run/hf_local.tum');T=np.array(r[field]);k=t>=int(round(r['map_stats']['anchor_bound_state_s']*1e9))
        # One common diagnostic map/ENU gauge fixed causally at approval.
        i,x=eval_track(t[k],P[k],times,T,c['origin_lat_lon_ellipsoid_h'],True)
        arms[name]=dict(zip(i.tolist(),x))
    measured('M-recorded',m,r,'anchor_T_map_hf_world')
    extra={}
    for root in new:
        a=read(root/'report.json')
        if a['stage']=='Map-4V-M-recorded':
            name='M-dense' if (root/'arm/dense-source.json').exists() else 'M-rebuilt-adapter'
            assert a['source_map_sha256']==c['source_map_sha256'] and a['common_input']==r['common_input']
            measured(name,root,a,'anchor_T_map_hf_world')
        else:
            assert a['contract_sha256']==sha(H/'CONTRACT.json')
            for k,v in a['fingerprints'].items():
                if a.get('dense_map') and k=='/map/prior_pose':assert v==a['dense_source']['map_fingerprint']
                else:assert c['shared_fingerprints'][k]==v
            name=a['arm']+('-dense' if a.get('dense_map') else '')
            measured(name,root,a,'T_enu_world');extra[name]=a
    matched={}
    if extra:
        assert 'G-anchor' in extra and extra['G-anchor']['map_count']==0
        for name,x in extra.items():
            if name=='G-anchor':continue
            assert x['map_count']>0
            for k in ('/livox/imu','/lio/odom','/rtk/fixed','/map/prior_anchor'):assert extra['G-anchor']['fingerprints'][k]==x['fingerprints'][k]
            a=set(extra['G-anchor']['GNSS_submit_epochs_ns']);b=set(x['GNSS_submit_epochs_ns'])
            matched[name]=dict(same_epochs=a==b,anchor_only_count=len(a),joint_count=len(b),common_count=len(a&b))
    common=sorted(set.intersection(*(set(x) for x in arms.values())));assert len(common)>=15 and all(times[i]>c['approval_ns'] for i in common)
    ga,gb=old['source_largest_fixed_gap_ns'];t=times[common];map_end=max(x['source_ns'] for x in read(m/'arm/map-plan.json')['map_rows'])
    masks={'all':np.ones(len(common),bool),'during_map_observations':t<=map_end,'after_map_observations':t>map_end,'inside_longest_fixed_gap':(t>ga)&(t<gb),'after_longest_fixed_gap':t>=gb}
    scores={}
    for n,x in arms.items():
        e=np.array([x[i] for i in common])-truth[common];scores[n]={k:metric(e[z]) if z.any() else None for k,z in masks.items()}
    out.mkdir(parents=True,exist_ok=True);res=dict(stage='Map-4W-post-anchor-independent-diagnostic',common_ids=[rows[i]['point_id'] for i in common],excluded_ids=[rows[i]['point_id'] for i in range(len(rows)) if i not in common],source_map_sha256=c['source_map_sha256'],map_end_ns=map_end,largest_fixed_gap_ns=[ga,gb],scores=scores,actual_joint_same_gnss_epochs=bool(matched) and all(x['same_epochs'] for x in matched.values()),GNSS_epoch_comparability=matched,no_query_fit=True,source_survey_gate_only=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',res);print(res,flush=True)
if __name__=='__main__':score(*map(Path,sys.argv[1:]))
