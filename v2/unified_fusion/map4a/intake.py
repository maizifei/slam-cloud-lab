"""Independent map-only transfer and HF source interface audit, D03/D04.
Uses immutable partner-branch archives, NEVER query point contents/reference
poses. Causal producer poses are audited but do not enter map retention.
No graph input, no GNSS synthesis, no claimed absolute pose or accuracy.
"""
import csv,json,sys,collections
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3e'))
from coverage_geometry import balanced,read_pcd,pcd_bytes,sha,digest,tile_rows
sys.path.insert(0,str(U/'p3ar1'))
import receipt
MAPS={'D03':('0934237c00731289ec0102b62ebd200fcd6fa18e7d9fd2811f40ddc107751c1d',336870,2029,2029),
      'D04':('d80854cdcb6c6cf7bbb57fa69e4ced11770bda6a154253b21781d0e757eace08',1981707,5119,5112)}
RATIO=108106/416818
def read(p):return json.loads(p.read_text())
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))
def model(x):
    # Same PCA neighborhood thresholds as frozen K12-MS implementation;
    # chunk only the temporary allocations, not the KD tree or neighborhoods.
    tree=cKDTree(x);valid={}
    for k in (12,6):
        ok=np.empty(len(x),bool)
        for i in range(0,len(x),32768):
            z=x[i:i+32768];d,idx=tree.query(z,k=k,workers=2)
            q=x[idx];q-=q.mean(axis=1)[:,None,:]
            v=np.linalg.eigvalsh(np.einsum('nki,nkj->nij',q,q)/k)
            ok[i:i+len(z)]=(d[:,-1]<.65)&(v[:,1]>1e-6)&(v[:,0]<.15*v[:,1])
        valid[k]=ok
    return tree,valid[12],valid[6]
def cells(x,s):
    return np.floor(x/s).astype(np.int64)
def evaluate(a,sel,tree,k12,k6):
    x=a[sel];d,i=tree.query(a,k=1,workers=2);near=d<.5;union=k12|k6
    return dict(points=len(x),occupied_1m_voxels=len(np.unique(cells(x,1.),axis=0)),occupied_20m_tiles=len(np.unique(tile_rows(x),axis=0)),
        model=dict(k12_valid=int(k12.sum()),k6_valid=int(k6.sum()),k6_only=int((~k12&k6).sum()),valid=int(union.sum()),points=len(x)),
        source_nearest_distance_p95_m=float(np.quantile(d,.95)),source_nearest_distance_p99_m=float(np.quantile(d,.99)),
        source_nearest_within_05m_fraction=float(near.mean()),source_nearest_union_valid_within_05m_fraction=float((near&union[i]).mean()),
        source_nearest_k12_valid_within_05m_fraction=float((near&k12[i]).mean()),source_map_representation_not_query_accuracy=True)
def geometry(map_path,out,ds):
    h,n,*_=MAPS[ds];assert sha(map_path)==h
    names,a=read_pcd(map_path);assert len(a)==n
    xyz=a[:,:3].astype(np.float64);budget=round(n*RATIO)
    budgets={'26':budget,'52':round(n*216842/416818)}
    c,inv,ct=np.unique(cells(xyz,1.),axis=0,return_inverse=True,return_counts=True);inv=inv.ravel()
    tree,k12,k6=model(xyz);full=evaluate(xyz,np.ones(n,bool),tree,k12,k6)
    del tree
    idx=np.arange(n);key=(idx*2654435761)%4294967296
    order=np.lexsort((idx,key,~k12,inv));ranks=np.arange(n)-np.repeat(np.cumsum(ct)-ct,ct)
    results={};feasible={}
    for level,count in budgets.items():
        feasible[level]=count>=len(c)
        if not feasible[level]:continue
        b=balanced(a,count);quota=np.bincount(inv[b],minlength=len(c));assert np.all(quota>=1)
        p=np.zeros(n,bool);pick=order[ranks<quota[inv[order]]];p[pick]=True
        assert len(pick)==count and np.array_equal(np.bincount(inv[p],minlength=len(c)),quota)
        for label,s in [('balanced-'+level,b),('normal-priority-'+level,p)]:
            f=out/(label+'.pcd');raw=pcd_bytes(names,a[s]);f.write_bytes(raw)
            assert len(a[s])==count and np.all(np.diff(np.flatnonzero(s))>0)
            tree,k,fine=model(xyz[s]);m=evaluate(xyz,s,tree,k,fine)
            assert m['occupied_1m_voxels']==full['occupied_1m_voxels'] and m['occupied_20m_tiles']==full['occupied_20m_tiles']
            m.update(map_sha256=sha(f),payload_sha256=digest(a[s].tobytes()),exact_original_point_subset=True,order_preserved=True)
            results[label]=m;del tree
    return dict(map_sha256=h,points=n,budget=budget,budgets=budgets,feasible=feasible,
        full=full,retained=results,matched_per_1m_voxel_budget=True,no_query_cloud_or_pose_used=True,
        same_normal_cutoffs_as_construction=True,normal_model_recomputed_on_retained_points=True)

def gaps(x):
    d=np.diff(x)/1e6;return dict(n=len(x),nonincreasing=int(np.sum(d<=0)),max_ms=float(d.max()),p95_ms=float(np.quantile(d,.95)),over_100ms=int((d>100).sum()),over_500ms=int((d>500).sum()))
def interface(ds,cat,native,audit):
    m=read(cat/'manifest.json');n=read(native/'full-lio-source-manifest.json');r=read(native/'receipt.json');z=read(audit/'result.json')
    assert all(x['dataset']==ds for x in (m,n,r,z)) and m['qualified_full_catalog'] and r['complete'] and z['complete']
    assert sha(cat/'manifest.json')==n['catalog_sha256'] and sha(cat/'sensor-index.csv')==m['sensor_index_sha256']==n['sensor_index_sha256']
    assert m['map_sha256']==MAPS[ds][0] and sha(native/'full-lio-source-manifest.json')==r['manifest_sha256']==z['source_manifest_sha256']
    assert sha(native/'receipt.json')==z['receipt_sha256'] and sha(native/'imu-odom.jsonl')==z['imu_pose_sha256'] and sha(native/'lio-odom.jsonl')==z['lio_pose_sha256']
    assert sha(audit/'causal-plan.csv')==z['causal_plan_sha256']
    assert not any(r[k] for k in ('map_access','reference_access','seed_access')) and not any(n[k] for k in ('map_access','reference_access','seed_access'))
    ix=csvrows(cat/'sensor-index.csv');counts=collections.Counter(x['topic'] for x in ix)
    assert all(counts[k]==v['count'] for k,v in m['stream_summary'].items())
    assert all('gnss' not in k.lower() and 'gps' not in k.lower() and 'NavSatFix' not in typ for k,typ in m['topics'].items())
    ix_set={(int(x['stamp_ns']),int(x['bag_ns'])) for x in ix if x['topic']==m['s1_cloud_topic']}
    imu=np.array([int(x['stamp_ns']) for x in ix if x['topic']=='/livox/imu'],np.int64)
    lio=[json.loads(l) for l in (native/'imu-odom.jsonl').open()]
    a=np.array([x['stamp_ns'] for x in lio],np.int64);b=np.array([x['recv_mono_ns'] for x in lio],np.int64);v=np.array([x['pose'] for x in lio])
    assert np.all(np.diff(a)>0) and np.all(np.diff(b)>=0) and np.isfinite(v).all() and np.max(abs(np.linalg.norm(v[:,3:],axis=1)-1))<1e-4
    assert set(x['frame'] for x in lio)=={'world'} and set(x['child'] for x in lio)=={''}
    rows=csvrows(audit/'causal-plan.csv');avail=0;age=[];missing=[]
    for y in rows:
        q,bag,sc=map(int,(y['query_ns'],y['bag_ns'],y['scheduled_ns']))
        assert (q,bag) in ix_set and sc==r['schedule_mono_ns']+bag-r['first_bag_ns']
        i=min(np.searchsorted(a,q,side='right'),np.searchsorted(b,sc,side='right'))-1
        good=i>=0 and q-a[i]<=100_000_000
        assert good==(y['available']=='True'),(q,i,good,y)
        if good:
            assert a[i]==int(y['source_stamp_ns']) and b[i]==int(y['source_receive_ns']) and q-a[i]==int(y['age_ns'])
            avail+=1;age.append(q-a[i])
        else:missing.append(q)
    assert len(rows)==z['expected']==MAPS[ds][2] and avail==z['available']==MAPS[ds][3]
    return dict(source_input_counts=dict(counts),native_lio_counts=r['counts'],native_high_rate_stamp_gap=gaps(a),original_imu_stamp_gap=gaps(imu),
        expected_query_epochs=len(rows),causal_pose_available=avail,missing_query_ns=missing,causal_plan_reproduced=True,
        max_causal_pose_age_ms=max(age)/1e6,source_stamp_and_native_receive_time_both_causal=True,strict_high_rate_stamps=True,
        native_pose_semantics=r['native_output_semantics'],native_child_frame_empty=True,extrinsic_policy=r['extrinsic_policy'],imu_unit_policy=r['input_imu_units'],
        gnss_in_qualified_catalog=False,gnss_for_first_map_only_hf_experiment_enabled=False,reference_or_seed_pose_used=False,
        independent_map_frame_binding_not_yet_admitted=True,missing_cloud_deskew_output_for_HF=True,
        adapter_frame_and_covariance_pending=True,absolute_accuracy_not_admitted=True)
def run(ds,root,out):
    root=Path(root);out=Path(out);out.mkdir(parents=True,exist_ok=True)
    names=[f'pm-e05-global-consumer-{ds}',f'pm-e06-b2-e5-a-catalog-{ds}',f'pm-e06-b2-e5-d1-S3-LIO-{ds}',f'pm-e06-b2-e5-d1-S3-audit-{ds}']
    lock=read(H/'ASSET_LOCK.json')
    roots=[root/n for n in names]
    for n,p in zip(names,roots):receipt.tree(lock[n],p)
    # Map selection sees only map.pcd, not any source trajectory or query cloud.
    h=interface(ds,*roots[1:])
    g=geometry(roots[0]/'map.pcd',out,ds)
    local=read(H/'LOCAL_PREFLIGHT.json')[ds];reference=local['geometry']['retained']
    old=local['source_interface']
    for k in ('source_input_counts','native_lio_counts','expected_query_epochs','causal_pose_available','missing_query_ns','native_pose_semantics'):
        assert h[k]==old[k],k
    for k in ('native_high_rate_stamp_gap','original_imu_stamp_gap'):
        assert all(abs(h[k][m]-old[k][m])<1e-8 for m in h[k])
    matching={k:dict(map_bytes_match=v['map_sha256']==reference[k]['map_sha256'],normal_counts_match=v['model']==reference[k]['model']) for k,v in g['retained'].items()}
    z=dict(stage='Map-4-A1-intake',dataset=ds,geometry=g,source_interface=h,
        local_preflight_reproduction=matching,all_candidate_maps_match_local=all(all(v.values()) for v in matching.values()),
        partner_branch_frozen_commit='db89a46e13475f06c80e1cf2ce5331aaa761455e',
        raw_db_payloads_not_restored=True,source_catalog_and_lio_evidence_only=True,
        hf_replay_not_started=True,map_accuracy_not_admitted=True,promotion=False)
    receipt.write(out/'report.json',z);print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':run(*sys.argv[1:])
