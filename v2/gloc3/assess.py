"""Evaluator-only pose comparison in original LiDAR frame; never tune thresholds.
All selected queries remain in denominators; reference-dependent strata are not input.
"""
from pathlib import Path as P
import sys,json,collections
import numpy as np
from scipy.spatial import cKDTree
from geometry import sha,dump,rigid,transform,voxel
inputs,witness,references,preds,out=map(P,sys.argv[1:6]);out.mkdir(exist_ok=True)
summary={};allrows=[];audit={}
def rot_err(A,B):return float(np.degrees(np.arccos(np.clip((np.trace(A[:3,:3].T@B[:3,:3])-1)/2,-1,1))))
def err(T,G):return {'translation_m':float(np.linalg.norm(T[:3,3]-G[:3,3])),'rotation_deg':rot_err(T,G),'horizontal_m':float(np.linalg.norm(T[:2,3]-G[:2,3]))}
def support(tree,x,T):
    if not len(x):return None
    d,_=tree.query(transform(T,x),k=1,workers=1)
    return {'support_0.3m':float(np.mean(d<=.3)),'support_0.5m':float(np.mean(d<=.5)),'support_1m':float(np.mean(d<=1.)),'median_m':float(np.median(d))}
def pct(x):return float(np.mean(x)) if x else None
def med(x):return float(np.median(x)) if x else None
def rate(k,n):return k/n if n else None
METHODS=['bbs','sc-kiss','inlier','bev']
for mode in ['jeplo','koide-outdoor','koide-indoor']:
    I=inputs/mode;W=witness/mode;R=references/mode
    if not (I/'manifest.json').exists() or not (W/'manifest.json').exists():
        summary[mode]={'status':'missing_input_or_witness'};continue
    try:
        m=np.load(I/'map.npy',allow_pickle=False);meta=json.loads((I/'manifest.json').read_text());assert sha(I/'map.npy')==meta['map_sha256']
        wm=json.loads((W/'manifest.json').read_text());Wm={q['id']:q for q in wm['queries']}
        refer=json.loads((R/'query-reference.json').read_text());assert refer['mode']==mode
        refs={r['id']:r for r in refer['queries']};assert len(refs)==24
        tree=cKDTree(m);centers={a['id']:np.asarray(a['center']) for a in meta['anchors']};rad=5. if mode=='koide-outdoor' else 2.
        data={};qa=[]
        for q in meta['queries']:
            id=q['id'];assert id in refs
            path=W/(id+'.npy');assert sha(path)==Wm[id]['sha256']==q['witness_sha256']
            x=voxel(np.load(path,allow_pickle=False),.1,15000);r=refs[id]
            G=np.asarray(r['T_map_query']) if r.get('T_map_query') is not None else None
            if G is not None:assert rigid(G)
            oracle=support(tree,x,G) if G is not None else None
            cls='no_reference' if G is None else ('supported' if oracle and oracle['support_0.3m']>=.6 else 'low_support_proxy')
            g=q['gravity'];ga=None
            if G is not None and 'up_lidar' in g:
                u=G[:3,:3].T@np.array([0.,0.,1.]);ga=float(np.degrees(np.arccos(np.clip(np.dot(u,np.asarray(g['up_lidar'])),-1,1))))
            nd=min(float(np.linalg.norm(c-G[:3,3])) for c in centers.values()) if G is not None else None
            data[id]={'G':G,'x':x,'class':cls,'oracle':oracle,'gravity_valid':g['valid'],'gravity_angle_deg':ga,'nearest_anchor_m':nd}
            qa.append({'id':id,'class':cls,'oracle':oracle,'gravity_valid':g['valid'],'gravity_reason':g['reason'],'gravity_angle_deg':ga,'nearest_anchor_m':nd})
        audit[mode]={'reference_semantics':'independent_MoCap_common_frame_geometric_consistency_only' if mode=='jeplo' else 'publisher_registration_derived_reference','classes':dict(collections.Counter(d['class'] for d in data.values())),'gravity_valid':sum(d['gravity_valid'] for d in data.values()),'gravity_angle_median_valid_deg':med([d['gravity_angle_deg'] for d in data.values() if d['gravity_valid'] and d['gravity_angle_deg'] is not None]),'anchor_radius_m':rad,'anchor_coverage_reference':pct([d['nearest_anchor_m']<=rad for d in data.values() if d['nearest_anchor_m'] is not None]),'queries':qa}
        results={}
        for method in METHODS:
            p=preds/method/mode/'predictions.json'
            if not p.exists():results[method]={'status':'missing_predictions','expected_queries':len(data)};continue
            a=json.loads(p.read_text());assert a['input_manifest_sha256']==sha(I/'manifest.json') and a['map_sha256']==meta['map_sha256'] and a['dataset']==mode
            rows={r['query_id']:r for r in a['rows']};stat=collections.Counter();gate=collections.Counter();times=[];errors=[];native_errors=[];rec={k:[] for k in (1,5,10)};supported=0;low=0;noref=0;accepted=0;supported_true={'.5m_5deg':0,'1m_10deg':0,'2m_15deg':0};wrong=0;low_accept=0;native_count=0;unknown_accept=0
            for id,d in data.items():
                r=rows.get(id,{'query_id':id,'status':'missing_query','candidates':[]});G=d['G'];stat[r['status']]+=1
                if 'total_wrapper_seconds' in r:times.append(r['total_wrapper_seconds'])
                if d['class']=='supported':supported+=1
                elif d['class']=='low_support_proxy':low+=1
                else:noref+=1
                rank=r.get('retrieval_rank',[])
                if method!='bbs' and G is not None and d['gravity_valid'] and d['class']=='supported':
                    for k in rec:rec[k].append(any(np.linalg.norm(centers[i]-G[:3,3])<=rad for i in rank[:k]))
                first=None
                for c in r['candidates']:
                    if 'T_map_query' in c:
                        T=np.asarray(c['T_map_query']);assert rigid(T);c['raw_witness']=support(tree,d['x'],T)
                        if G is not None:c['native_error']=err(T,G)
                        if c.get('native_accepted') and first is None:first=c
                    ref=c.get('common_refinement',{})
                    if 'T_map_query' in ref:
                        T=np.asarray(ref['T_map_query']);assert rigid(T);ref['witness']=support(tree,d['x'],T)
                        if G is not None:ref['error']=err(T,G)
                if first is not None:
                    native_count+=1
                    if 'native_error' in first:native_errors.append(first['native_error'])
                status=r.get('common_gate_status','not_run');gate[status]+=1
                idx=r.get('common_selected_candidate')
                if status=='pose_candidate':
                    assert idx is not None;accepted+=1
                    c=r['candidates'][idx]['common_refinement'];e=c.get('error')
                    if d['class']=='supported' and e:
                        good=e['translation_m']<=1. and e['rotation_deg']<=10.
                        if not good:wrong+=1
                        for k,t,b in [('.5m_5deg',.5,5.),('1m_10deg',1.,10.),('2m_15deg',2.,15.)]:
                            supported_true[k]+=int(e['translation_m']<=t and e['rotation_deg']<=b)
                    elif d['class']=='low_support_proxy':low_accept+=1
                    else:unknown_accept+=1
                    if e:errors.append(e)
                allrows.append({'dataset':mode,'method':method,'reference_class':d['class'],'reference_oracle':d['oracle'],'gravity_valid':d['gravity_valid'],'gravity_angle_deg':d['gravity_angle_deg'],**r})
            results[method]={'status':'evaluated','expected_queries':len(data),'statuses':dict(stat),'common_gate_statuses':dict(gate),'reference_supported':supported,'low_support_proxy':low,'no_reference':noref,'native_pose_queries':native_count,'common_accepted':accepted,'supported_correct_counts':supported_true,'supported_correct_rates_all_supported':{k:rate(v,supported) for k,v in supported_true.items()},'supported_wrong_accepted_at_1m_10deg':wrong,'low_support_proxy_accepted':low_accept,'unlabeled_accepted':unknown_accept,'recall_supported_gravity_valid':{f'R@{k}':pct(x) for k,x in rec.items()},'recall_denominator':len(rec[1]),'translation_error_m_median_conditional_common':med([e['translation_m'] for e in errors]),'rotation_error_deg_median_conditional_common':med([e['rotation_deg'] for e in errors]),'translation_error_m_median_conditional_native':med([e['translation_m'] for e in native_errors]),'rotation_error_deg_median_conditional_native':med([e['rotation_deg'] for e in native_errors]),'median_wrapper_seconds':med(times),'preprocessing_seconds':a['index']['preprocessing_seconds'],'rss_kib_parent':a.get('max_rss_kib_parent'),'rss_kib_children':a.get('max_rss_kib_children')}
        summary[mode]=results
    except Exception as e:
        summary[mode]={'status':'assessment_error','error':repr(e)};raise
    finally:
        dump(out/'summary.json',{'scope':'reference_labeled_diagnostic_not_final_benchmark','datasets':summary});dump(out/'reference_audit.json',audit);dump(out/'scored_rows.json',allrows)
print(json.dumps({'scope':'reference_labeled_diagnostic','dataset_audit':{k:{x:y for x,y in v.items() if x!='queries'} for k,v in audit.items()},'datasets':summary},indent=2),flush=True)
