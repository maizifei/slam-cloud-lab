"""Offline reference-free startup/overlap screen. Query measured GNSS only.
No actual GNSS delivery causality or HF admission inferred from sidecar replay.
"""
import sys,collections
from pathlib import Path
import numpy as np
from contracts import read,write
from geom_assets import sha,verify_tape,scan_rows,pcd
from georef import *
def main(tape,maproot,geo,out):
    m=verify_tape(tape,'stadtgarten_seq2');M=read(maproot/'report.json');G=read(geo/'report.json')
    assert M['source_sequence']==G['source_seq']=='stadtgarten_seq1' and M['source_manifest_sha256']==G['source_manifest_sha256']
    assert sha(maproot/'map.pcd')==M['map_sha256'] and not M['uses_query_data'] and not G['query_reference_read']
    report=dict(stage='Map-4S-Stadtgarten-query-overlap',query_sequence=m['sequence'],map_sha256=M['map_sha256'],query_manifest_sha256=sha(tape/'source-manifest.json'),source_manifest_sha256=M['source_manifest_sha256'],reference_absent=True,actual_HF_admission=False,formal_accuracy=False,promotion=False,source_georef_qualified=G['georef_candidate_qualified'])
    def done(**v):write(out/'report.json',dict(report,**v))
    z=G['GNSS_ENU']
    if not z['qualified']:return done(disposition='source_GNSS_geo_not_qualified',map_attempts=0)
    t,P=load_track(tape/'local.txt');gt,v=sidecar(tape/'gnss_sidecar.txt');c=read(tape/'calibration.json')
    f=np.flatnonzero(v[:,3]==4);pairs,x,Q=interp(t,P,gt[f]);f=f[pairs]
    if len(f)<150:return done(disposition='insufficient_fixed_epochs',map_attempts=0)
    x+=Q.apply(c['t_imu_antenna_m']);y=enu(v[f,:3],np.array(z['origin_lat_lon_ellipsoid_h']));g=gt[f]
    # Source-time-only screening: earliest prefix reaching 15 s and 5 m motion
    # with a separate subsequent 5 s heldout interval. No GT/future re-fit.
    start=int(g[0]);train_end=int(np.searchsorted(g,start+15*NS,side='right'))
    held_end=int(np.searchsorted(g,start+20*NS,side='right'))
    if train_end<100 or held_end-train_end<30 or g[train_end-1]-g[0]<14*NS or g[held_end-1]-g[train_end]<4*NS:return done(disposition='first_20s_fixed_window_insufficient',map_attempts=0)
    if np.max(np.diff(g[:held_end]))>300_000_000 or np.linalg.norm(x[train_end-1,:2]-x[0,:2])<5:return done(disposition='first_20s_not_continuous_or_motion_insufficient',map_attempts=0)
    F,singular=fit(x[:train_end],y[:train_end]);fit0=metric(apply(F,x[:train_end])-y[:train_end]);test=metric(apply(F,x[train_end:held_end])-y[train_end:held_end])
    if singular<=1 or fit0['xyz_rmse_m']>.25 or test['xyz_rmse_m']>.30:return done(disposition='query_GNSS_seed_screen_failed',map_attempts=0,seed_fit=fit0,seed_heldout=test)
    cut=int(g[held_end-1])+200_000_000
    A=np.linalg.inv(np.array(z['T_target_map']))@F
    arr=[row for row in scan_rows(tape) if row[1]>cut]
    if not arr:return done(disposition='no_post_seed_scan',map_attempts=0)
    # Independent all-session inspection roster sampled without quality labels.
    # Unchanged Construction K12-MS-guard; independent temporal seeds only.
    U=Path(__file__).resolve().parent.parent
    sys.path.insert(0,str(U/'map2e'))
    from guard import GuardModels,solve_guard
    model=GuardModels(maproot/'map.pcd');rows=[]
    ix=np.unique(np.linspace(0,len(arr)-1,min(48,len(arr)),dtype=int))
    for i in ix:
        p,n,q=arr[i];T=np.eye(4);T[:3,:3]=Rotation.from_quat(q[3:]).as_matrix();T[:3,3]=q[:3]
        seed=A@T;X,r=solve_guard(model,pcd(p),seed)
        rows.append(dict(source_ns=n,reason=r['reason'],route=r['route'],accepted=X is not None))
    done(disposition='shadow_screen_complete',seed_fit=fit0,seed_heldout=test,seed_available_source_ns=cut,map_attempts=len(rows),accepted=sum(x['accepted'] for x in rows),reasons=dict(collections.Counter(x['reason'] for x in rows)),rows=rows,not_actual_receive_latency=True,not_global_relocalization=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
