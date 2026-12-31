"""Prefix geometry-only shadow. Map4S entire-map negative remains frozen.
Source-only 120 s submap; no query control points, no map factor delivery."""
import sys,collections
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import *
from geom_assets import verify_tape,scan_rows,pcd,voxel,write_pcd,sha
def run(source,query,out):
    sm=verify_tape(source,'stadtgarten_seq1');qm=verify_tape(query,'stadtgarten_seq2')
    out.mkdir(parents=True,exist_ok=True)
    def paired(tape,origin=None):
        t,P=load_track(tape/'local.txt');gt,v=sidecar(tape/'gnss_sidecar.txt');c=read(tape/'calibration.json');f=np.flatnonzero(v[:,3]==4)
        j,x,Q=interp(t,P,gt[f]);f=f[j];x+=Q.apply(c['t_imu_antenna_m']);origin=v[0,:3] if origin is None else origin
        return gt[f],x,enu(v[f,:3],origin),origin
    st,x,y,origin=paired(source);ix=np.flatnonzero(st-st[0]<=120*NS);k=int(.6*len(ix));geo=fit_metric(x,y,ix[:k],ix[k:]);assert geo['qualified']
    # Source-only submap, no global/survey qualification, fit/holdout determined without query.
    ar=[r for r in scan_rows(source) if r[1]<=st[0]+120*NS];xs=[];ws=[];raw=0
    for p,t,q in ar:
        a=Rotation.from_quat(q[3:]).apply(pcd(p))+q[:3];raw+=len(a);b,w=voxel(a,np.ones(len(a)),.25);xs.append(b);ws.append(w)
    xyz,w=voxel(np.concatenate(xs),np.concatenate(ws),.25);assert int(w.sum())==raw and len(xyz)>10000
    mp=out/'prefix_map.pcd';write_pcd(mp,xyz)
    qt,a,b,_=paired(query,origin);start=qt[0]
    # Measurement-only startup: initial 15/20 s fails observed motion;
    # fixed 30/45 s candidate tested separately, with interpolation-gap
    # accounting. It is intentionally NOT the frozen global startup gate.
    n=int(np.searchsorted(qt,start+30*NS,side='right'));m=int(np.searchsorted(qt,start+45*NS,side='right'))
    assert n>=100 and m-n>=100 and qt[n-1]-start>=29*NS and qt[m-1]-qt[n]>=14*NS
    qgeo=fit_metric(a,b,np.arange(n),np.arange(n,m));move=float(np.linalg.norm(a[n-1,:2]-a[0,:2]));gap=float(np.diff(qt[:m]).max()/NS)
    report=dict(stage='Map-4T-Stadtgarten-prefix-shadow',source_manifest_sha256=sha(source/'source-manifest.json'),query_manifest_sha256=sha(query/'source-manifest.json'),map_sha256=sha(mp),source_prefix_seconds=120,source_scan_count=len(ar),map_points=len(xyz),source_prefix_gnss=geo,query_seed=qgeo,query_seed_motion_m=move,query_interpolated_pair_max_gap_s=gap,query_seed_available_ns=int(qt[m-1])+200_000_000,original_global_startup_gate_pass=False,global_map_admission=False,source_survey_qualified=False,query_reference_read=False,actual_HF_admission=False,formal_accuracy=False,promotion=False)
    if not qgeo['qualified'] or move<5 or gap>.6:
        write(out/'report.json',dict(report,attempts=0,disposition='diagnostic_seed_failed'));return
    A=np.linalg.inv(np.array(geo['T_target_map']))@np.array(qgeo['T_target_map'])
    scans=[r for r in scan_rows(query) if r[1]>report['query_seed_available_ns']]
    early=[i for i,r in enumerate(scans) if r[1]<=start+120*NS]
    sel=set(np.linspace(0,len(scans)-1,min(24,len(scans)),dtype=int))
    if early:sel.update(np.linspace(early[0],early[-1],min(24,len(early)),dtype=int))
    sys.path.insert(0,str(H.parent/'map2e'));from guard import GuardModels,solve_guard
    model=GuardModels(mp);rows=[]
    for i in sorted(sel):
        p,t,q=scans[i];T=np.eye(4);T[:3,:3]=Rotation.from_quat(q[3:]).as_matrix();T[:3,3]=q[:3]
        seed=A@T;X,r=solve_guard(model,pcd(p),seed)
        rows.append(dict(source_ns=t,from_query_start_s=(t-int(start))/NS,reason=r['reason'],route=r['route'],accepted=X is not None,seed_position_m=seed[:3,3].tolist(),accepted_position_m=X[:3,3].tolist() if X is not None else None))
    write(out/'report.json',dict(report,attempts=len(rows),accepted=sum(r['accepted'] for r in rows),reason_counts=dict(collections.Counter(r['reason'] for r in rows)),rows=rows,disposition='geometry_shadow_only'))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
