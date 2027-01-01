"""Cross-session geometry probe on new source-only maps, fixed query seed and
47-epoch roster, unchanged K12-MS guard. No query survey or HF admission."""
import sys,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import ecef,sidecar
from geom_assets import verify_tape,scan_rows,pcd,sha
from contracts import read,write
sys.path.insert(0,str(H.parent/'map4u'))
from audit import fixed_frame
sys.path.insert(0,str(H.parent/'map2e'))
from guard import GuardModels,solve_guard,split
from geometry import support,g
def mat(q):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(q[3:]).as_matrix();T[:3,3]=q[:3];return T
def ecef_enu_rotation(o):
    a,b=np.deg2rad(o[:2]);return np.array([[-np.sin(b),np.cos(b),0],[-np.sin(a)*np.cos(b),-np.sin(a)*np.sin(b),np.cos(a)],[np.cos(a)*np.cos(b),np.cos(a)*np.sin(b),np.sin(a)]])
def change(o,t):
    a=ecef_enu_rotation(o);b=ecef_enu_rotation(t);T=np.eye(4);T[:3,:3]=b@a.T;T[:3,3]=b@(ecef(np.array([o]))[0]-ecef(np.array([t]))[0]);return T
def run(mode,source,query,shadow,candidate,out,native=None):
    sm=verify_tape(source,'stadtgarten_seq1');qm=verify_tape(query,'stadtgarten_seq2');old=read(shadow/'report.json');c=read(candidate/'report.json')
    assert c['source_manifest_sha256']==old['source_manifest_sha256']==sha(source/'source-manifest.json') and old['query_manifest_sha256']==sha(query/'source-manifest.json')
    assert old['attempts']==47 and old['reason_counts']=={'rank':47} and not old['global_map_admission']
    gt,v=sidecar(source/'gnss_sidecar.txt');origin=v[0,:3];F=np.array(old['query_seed']['T_target_map'])
    if mode=='native':
        assert native is not None and c['candidate_map_built'] and c['no_query_data']
        mp=candidate/'source_hf_map.pcd';z=fixed_frame(native)
        # native HF world -> common source ENU -> query odom
        T=change(z['origin'],origin)@z['T'];A=np.linalg.inv(T)@F
    else:
        assert c['mode']==mode and not c['query_data_used'] and c['map_frame']=='source_common_ENU'
        assert np.max(abs(np.array(c['origin_lat_lon_h'])-origin))<1e-12
        mp=candidate/'map.pcd';A=F
    assert sha(mp)==c['map_sha256'];model=GuardModels(mp)
    arr=scan_rows(query);idx={t:i for i,(p,t,q) in enumerate(arr)};res={}
    for n in (1,5,15):
        rows=[]
        for q in old['rows']:
            i=idx[q['source_ns']];p,t,v=arr[i];T=mat(v);seed=A@T
            assert t>old['query_seed_available_ns'];parts=arr[max(0,i-n+1):i+1]
            x=np.concatenate([g.apply(np.linalg.inv(T)@mat(w),pcd(f)) for f,e,w in parts]) if n>1 else pcd(p)
            u=g.ds(x);s=support(model.base,u,seed);X,d=solve_guard(model,x,seed)
            check=split(model.model if d['route']=='MS-fallback' else model.base,x,seed) if X is not None else None
            row=dict(source_ns=int(t),source_scan_count=len(parts),seed_support=s,decision=d,accepted=X is not None,independent_split_pass=bool(check and check['passed']),split=check)
            if X is not None:row['T_map_imu']=X.tolist()
            rows.append(row)
        res[str(n)]=dict(attempts=len(rows),accepted=sum(r['accepted'] for r in rows),split_pass=sum(r['independent_split_pass'] for r in rows),seed_rank_pass=sum(r['seed_support']['full_rank'] for r in rows),median_near_fraction=float(np.median([r['seed_support']['near_fraction'] for r in rows])),reason_counts=dict(collections.Counter(r['decision']['reason'] for r in rows)),rows=rows)
        print(mode,n,{k:v for k,v in res[str(n)].items() if k!='rows'},flush=True)
    write(out/'report.json',dict(stage='Map-4V-corrected-map-query-shadow',mode=mode,source_manifest_sha256=sha(source/'source-manifest.json'),query_manifest_sha256=sha(query/'source-manifest.json'),map_sha256=sha(mp),source_report_sha256=sha(candidate/'report.json'),source_survey_gate_only=c.get('survey_gate_only',False),same_47_epochs=True,unchanged_matcher_thresholds=True,no_query_survey=True,causal_seed=True,causal_accumulation=True,normal_stats=model.stats(),accumulation=res,actual_HF_admission=False,formal_accuracy=False,promotion=False))
if __name__=='__main__':
    m,*a=sys.argv[1:];p=list(map(Path,a));run(m,*p)
