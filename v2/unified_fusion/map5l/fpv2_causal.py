"""Map-5-L/M: freeze earliest validated source-only binding. Run fixed and
past-match feedback on previously unused scans. No query truth, no formal
frame certification/factor publication. Separate map-to-map geometry check.
"""
import collections,json,sys,tempfile
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5kr'));import fpv2_bind as k
m=k.m

def binding(case,p,meta=True):
    lock=m.read(H/'BINDING_LOCK.json')['map5K-FPV2-'+case+'-binding']
    if meta:m.receipt.meta(lock)
    m.receipt.tree(lock,p)
    q=m.read(p/'report.json');w=m.read(p/'windows.json')
    assert q['case']==case and q['stage']=='completed' and q['cross_window_diagnostic_pass']
    assert not q['query_truth_read'] and not q['reference_seed_used'] and not q['promotion']
    assert len(w)==3 and w[0]['unique_heldout_pass'] and w[2]['unique_heldout_pass']
    good=lambda x:[r for r in x['evaluations'] if r['qualifies']]
    early,late=good(w[0]),good(w[2]);assert len(early)==len(late)==1
    B=np.array(early[0]['T_map_recorded_lio']);C=np.array(late[0]['T_map_recorded_lio'])
    assert m.delta(B,C)['position_m']<=1 and m.delta(B,C)['rotation_deg']<=5
    used={v for x in w for f in ('training_indices','heldout_indices') for v in x[f]}
    return q,w,B,C,used

def source(case,p,meta=True):
    lock=m.read(U/'map5h/ARTIFACT_LOCK.json')['map5F-FPV2-'+case+'-source-map']
    if meta:m.receipt.meta(lock)
    m.receipt.tree(lock,p)
    a=m.read(p/'report.json');assert a['stage']=='completed' and a['source_only_map'] and not a['uses_query_reference_for_map']
    f=p/a['map']['fine']['path'];c=p/a['map']['coarse']['path']
    assert m.receipt.sha(f)==a['map']['fine']['sha256'] and m.receipt.sha(c)==a['map']['coarse']['sha256']
    return f,c

def run(case,mp,qp,lio,bp,out):
    out.mkdir(parents=True,exist_ok=True)
    q=dict(stage='locked_input',case=case,reference_used=False,query_truth_read=False,formal_accuracy=False,online_runtime=False,raw_scans_not_deskewed=True,sensor_to_recorded_lio_pose_identity_hypothesis=True,emitted_HF_factors=0,promotion=False)
    rows=[]
    try:
        b,w,B,C,used=binding(case,bp)
        fine,_=source(case,mp)
        L=m.read(U/'map5h/ARTIFACT_LOCK.json')['map5G-FPV2-transition-native-query-tape'];m.receipt.meta(L);m.receipt.tree(L,qp)
        L=m.read(U/'map5h/LIO_LOCK.json');m.receipt.meta(L);m.receipt.tree(L,lio)
        a=m.read(qp/'report.json')
        assert a['stage']=='completed' and a['native_raw_scan_tape'] and not a['trajectory_truth_read']
        assert m.read(lio/'c6-evidence/qualification.json')['source_lock']['sha256']==a['source_lock']['source']['sha256']
        assert b['source_map_sha256']==m.receipt.sha(fine)
        assert b['query_roster_sha256']==a['roster_sha256']==m.receipt.sha(qp/'query-roster.json')
        r=m.read(qp/'query-roster.json');t,v=k.lidar_track(lio/'f2a2/C1/lio_local.tum')
        start=max(w[0]['heldout_indices']);A=B.copy()
        q.update(stage='evaluation',frozen_initial_binding=B.tolist(),binding_window=w[0]['window_fraction'],anchor_available_after_index=start,excluded_prior_probe_indices=sorted(used),later_window_not_used_to_seed_or_update=True)
        m.write(out/'report.json',q)
        with tempfile.TemporaryDirectory(prefix='map5l-') as d:
            tiles=m.Tiles(fine,Path(d))
            for idx,x in enumerate(r):
                if idx<=start:continue
                h=int(x['header_ns']);j=int(np.searchsorted(t,h,side='right')-1)
                scored=idx not in used
                row=dict(index=idx,header_ns=h,eligible_new=bool(scored),prior_window_probe=idx in used)
                if j<0 or h-int(t[j])>150_000_000:
                    row.update(reason='past_lio_unavailable');rows.append(row);continue
                rawpath=qp/'scans'/x['file'];assert m.receipt.sha(rawpath)==x['pcd_sha256'];raw=m.pcd(rawpath);O=m.g.pose(v[j])
                row.update(lio_ns=int(t[j]),past_lio_age_ns=h-int(t[j]),reason='associated')
                for mode,X in [('fixed',B),('feedback',A)]:
                    seed=X@O;z,T=m.trial(tiles,raw,seed);z['seed_map_sensor']=seed.tolist()
                    z['output_map_sensor']=(seed if T is None else T).tolist()
                    if T is not None:
                        z['correction']=m.delta(seed,T)
                        if mode=='feedback' and scored:A=T@np.linalg.inv(O)
                    row[mode]=z
                rows.append(row)
                if idx%10==0:print('index',idx,'new scans',sum(x['eligible_new'] for x in rows),'feedback accepted',sum(x.get('feedback',{}).get('accepted',False) and x['eligible_new'] for x in rows),flush=True);m.write(out/'rows.json',rows)
            cohorts={}
            for label,pred in [('unseen',lambda x:x['eligible_new']),('prior_probe_only',lambda x:not x['eligible_new']),('middle_window',lambda x:x['index'] in set(w[1]['training_indices']+w[1]['heldout_indices']))]:
                rr=[x for x in rows if pred(x)];z=dict(scheduled=len(rr),associated=sum('fixed' in x for x in rr),modes={})
                for mode in ('fixed','feedback'):
                    tests=[x[mode] for x in rr if mode in x];stats=m.stats(tests)
                    cor=[x['correction'] for x in tests if x['accepted']]
                    stats.update(accepted_fraction_of_scheduled=stats['split_pass']/len(rr) if rr else None,correction_max_m=max((x['position_m'] for x in cor),default=None),correction_max_deg=max((x['rotation_deg'] for x in cor),default=None))
                    z['modes'][mode]=stats
                cohorts[label]=z
            q.update(stage='completed',cohorts=cohorts,negative_test=tiles.negative_test,source_map_sha256=m.receipt.sha(fine),query_roster_sha256=a['roster_sha256'],diagnostic_continuity_gate=bool(cohorts['unseen']['modes']['feedback']['accepted_fraction_of_scheduled']>=.7),gate_note='provisional 70% strict-pass of newly scheduled rows, not accuracy or HF admission')
    finally:
        m.write(out/'rows.json',rows);m.write(out/'report.json',q);print(json.dumps(q,allow_nan=False),flush=True)

def cross(campus,north,bc,bn,out):
    out.mkdir(parents=True,exist_ok=True);q=dict(stage='input',case='FPV2-campus-north',query_truth_read=False,reference_used=False,formal_map_frame_certification=False,promotion=False,emitted_HF_factors=0)
    try:
        b0,_,B0,C0,_=binding('campus',bc);b1,_,B1,C1,_=binding('north',bn)
        f0,p0=source('campus',campus);f1,p1=source('north',north)
        assert b0['source_map_sha256']==m.receipt.sha(f0) and b1['source_map_sha256']==m.receipt.sha(f1)
        T=B0@np.linalg.inv(B1);T2=C0@np.linalg.inv(C1)
        x=m.pcd(p0);y=m.pcd(p1)
        tr=cKDTree(x);yr=cKDTree(y)
        def evaluate(a,b,tree,A):
            # Source-only points, no query points used; independent spatial tiles
            # and fixed bounding-box overlap cohort for fair comparison.
            z=m.g.apply(A,a);lo=b.min(0);hi=b.max(0);keep=np.all((z>=lo-1)&(z<=hi+1),axis=1)
            idx=np.where(keep)[0];idx=idx[::max(1,len(idx)//180000)]
            assert len(idx)>100
            a=a[idx];z=z[idx]
            d,_=tree.query(z,workers=2);d0,_=tree.query(a,workers=2)
            neg=A.copy();neg[:3,3]+=[5.,0,0];dn,_=tree.query(m.g.apply(neg,a),workers=2)
            def summarize(dd):return dict(n=len(dd),within_0p5_m=float(np.mean(dd<=.5)),within_1_m=float(np.mean(dd<=1.)),p50_m=float(np.median(dd)),p95_m=float(np.percentile(dd,95)))
            tiles=np.floor(z[:,:2]/50).astype(int);keys,idx=np.unique(tiles,axis=0,return_inverse=True)
            spatial=[]
            for j,key in enumerate(keys):
                mask=idx==j
                if mask.sum()>=100:spatial.append(dict(tile=key.tolist(),bound=summarize(d[mask]),identity=summarize(d0[mask])))
            return dict(geometry_binding=summarize(d),identity=summarize(d0),shifted_5m=summarize(dn),tiles=spatial,overlap_cohort='bound source points within target bounding box, incl sparse/unmatched areas')
        q.update(stage='completed',T_campus_north_initial=T.tolist(),T_campus_north_late=T2.tolist(),cross_window_relative_delta=m.delta(T,T2),north_in_campus=evaluate(y,x,tr,T),campus_in_north=evaluate(x,y,yr,np.linalg.inv(T)))
    finally:m.write(out/'report.json',q);print(json.dumps({k:v if not isinstance(v,dict) else {a:b for a,b in v.items() if a!='tiles'} for k,v in q.items()},allow_nan=False),flush=True)

if __name__=='__main__':
    if sys.argv[1]=='cross':cross(*map(Path,sys.argv[2:]))
    else:run(sys.argv[1],*map(Path,sys.argv[2:]))
