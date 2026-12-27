"""Post-hoc point-disjoint witness scoring; never infer truth from support."""
import sys,json,collections
from pathlib import Path as P
import numpy as np
from scipy.spatial import cKDTree
from geometry import sha,dump,rigid,transform
inp,hold,pred,out=map(P,sys.argv[1:5]);out.mkdir(parents=True,exist_ok=True)
m=np.load(inp/'map.npy',allow_pickle=False);meta=json.loads((inp/'manifest.json').read_text())
assert sha(inp/'map.npy')==meta['map_sha256']; tree=cKDTree(m)
wmeta=json.loads((hold/'manifest.json').read_text())
ws={}
for w in wmeta['queries']:
    p=hold/(w['id']+'.npy');assert sha(p)==w['sha256'];ws[w['id']]=np.load(p,allow_pickle=False)
qids=[q['id'] for q in meta['queries']]
allrows=[];summary={}
for method in ['bbs','sc-kiss','inlier','bev']:
    paths=list(pred.glob(f'gloc-2a-{method}-predictions/predictions.json'))
    if not paths:
        summary[method]={'status':'missing_predictions','expected_queries':len(qids),'pose_queries':0};continue
    a=json.loads(paths[0].read_text());assert a['query_ids']==qids and a['input_manifest_sha256']==sha(inp/'manifest.json')
    rows={r['query_id']:r for r in a['rows']};counts=collections.Counter();supports=[];times=[]
    for qid in qids:
        r=rows.get(qid,{'query_id':qid,'status':'missing_query','candidates':[]});counts[r['status']]+=1
        if 'total_wrapper_seconds' in r:times.append(r['total_wrapper_seconds'])
        x=ws[qid];valid=[]
        for c in r['candidates']:
            if 'T_map_query' not in c or not len(x):continue
            T=np.asarray(c['T_map_query']);assert rigid(T)
            d,_=tree.query(transform(T,x),k=1,workers=1);c['witness']={'n':len(d),'median_m':float(np.median(d)),**{f'support_{v}m':float(np.mean(d<=v)) for v in [.3,.5,1.]},'rmse_inliers_0.5m':float(np.sqrt(np.mean(d[d<=.5]**2))) if (d<=.5).any() else None}
            if c.get('native_accepted'):valid.append(c)
        if valid:
            supports.append(valid[0]['witness']['support_0.5m'])
            for ci in valid:
                Ti=np.asarray(ci['T_map_query']);ci['position_distances_to_other_accepted_m']=[float(np.linalg.norm(Ti[:3,3]-np.asarray(cj['T_map_query'])[:3,3])) for cj in valid if cj is not ci]
        allrows.append({'method':method,**r})
    summary[method]={'status':'evaluated_geometry_only','expected_queries':len(qids),'statuses':dict(counts),'native_pose_queries':len(supports),'first_accepted_witness_support_0.5m_median_conditional':float(np.median(supports)) if supports else None,'wrapper_seconds_median':float(np.median(times)) if times else None,'preprocessing_seconds':a['index']['preprocessing_seconds'],'peak_rss_kib_parent':a.get('max_rss_kib_parent'),'peak_rss_kib_children':a.get('max_rss_kib_children')}
r={'scope':'same_scan_point_witness_only_not_accuracy_or_independent_confirmation','map_points':len(m),'query_ids':qids,'summary':summary}
dump(out/'summary.json',r);dump(out/'scored_rows.json',allrows);print(json.dumps(r,indent=2),flush=True)
