"""Native body geometry + frozen matcher, fixed and causal arms; never read query truth.
Scan epoch is the native consumed state timestamp, not raw physical scan end."""
import collections,csv,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4e'))
from common import read,write,sha,lines,pose,stats,delta
sys.path.insert(0,str(U/'map4c'))
from match import binding,GuardModels,solve_guard
def main(ds,case,native,catalog,intake,map_path,out):
    out.mkdir(parents=True,exist_ok=True)
    b=read(native/'B1-report.json');r=read(native/'receipt.json');m=read(native/'full-lio-source-manifest.json')
    assert b['stage']=='Map-4-B1' and b['dataset']==ds and b['native_body_geometry_observed'] and b['raw_tape_identity_verified'] and not b['map_factor_admission']
    assert r['tape_sha256']==m['tape_sha256']==read(native/'parent-source-manifest.json')['tape_sha256']
    cat=read(catalog/'manifest.json');assert cat['dataset']==ds and cat['seed_sha256']==sha(catalog/'seed.json') and m['catalog_sha256']==sha(catalog/'manifest.json')
    seed=read(catalog/'seed.json');A,anchor=binding(native,seed);write(out/'fixed-binding.json',anchor)
    geom=read(intake/'report.json')['geometry'];assert geom['map_sha256']==cat['map_sha256']
    wanted=geom['map_sha256'] if case=='full' else geom['retained'][case]['map_sha256']
    assert sha(map_path)==wanted
    models=GuardModels(map_path);ms=models.stats()
    assert ms['selected_map_model']==(geom['full'] if case=='full' else geom['retained'][case])['model']
    low=collections.defaultdict(list);world=collections.defaultdict(list)
    for x in lines(native/'lio-odom.jsonl'):low[x['stamp_ns']].append(x)
    for x in lines(native/'world-callbacks.jsonl'):world[x['stamp_ns']].append(x)
    recs=[x for x in read(native/'native-body-roster.json') if x['selected']]
    assert len(recs)==b['selected']
    # Frozen 250ms shadow completion assumption, not measured online runtime.
    delay=250_000_000;pending=[];last=None;rows=[];prev=-1
    for x in recs:
        t=x['stamp_ns'];row=dict(index=x['index'],bin=x['bin'],stamp_ns=t,attempted=False,
            tail_fraction=x['uncompensated_tail_points']/x['points'],scan_end_ns=x['scan_end_ns'])
        if t<=anchor['seed_ns']:status='before_seed'
        elif not(x.get('same_epoch_causal_ros_pair') and x.get('published_world_xyz_byte_equal') and x['source_candidates']==1):status='unqualified_native_source'
        elif t<=prev:status='nonmonotonic_source'
        else:
            l,=low[t];w,=world[t];avail=max(l['recv_mono_ns'],w['recv_mono_ns'])
            if avail<anchor['seed_available_mono_ns']:status='before_seed_available'
            else:
                prev=t;L=pose(l['pose']);body=native/'native_trace'/f"body-{x['index']}.xyz"
                assert sha(body)==x['native_body_sha256'] and sha(native/'world_scans'/w['file'])==x['native_world_sha256']
                assert np.linalg.norm(L[:3,:3]-np.array(x['R_world_imu']))<.002 and np.linalg.norm(L[:3,3]-np.array(x['p_world_imu']))<1e-5
                P=np.fromfile(body,dtype='<f4').reshape(-1,3).astype(float);assert len(P)==x['points'] and np.isfinite(P).all()
                eligible=[p for p in pending if p[0]<t and p[1]<=avail]
                if eligible:last=max(eligible,key=lambda p:p[0]);pending=[p for p in pending if p[0]>last[0]]
                C=A if last is None else last[2]
                row.update(attempted=True,source_available_mono_ns=avail,delivery_bag_ns=r['first_bag_ns']+avail+delay-r['schedule_mono_ns'],
                    original_seq=x['original_seq'],body_sha256=x['native_body_sha256'],native_pose=L.tolist(),previous_accepted_ns=None if last is None else last[0],
                    previous_available_mono_ns=None if last is None else last[1])
                for arm,T in [('fixed',A@L),('causal',C@L)]:
                    begin=time.monotonic_ns();Y,s=solve_guard(models,P,T)
                    row[arm]=dict(status=s['reason'],geometry=s,seed_T_map_imu=T.tolist(),T_map_imu=None if Y is None else Y.tolist(),compute_ms=(time.monotonic_ns()-begin)/1e6)
                    assert (Y is None)==(s['reason']!='accepted')
                    if arm=='causal' and Y is not None:pending.append((t,avail+delay,Y@np.linalg.inv(L)))
                status='attempted'
        row['status']=status;rows.append(row)
    after=[x for x in rows if x['stamp_ns']>anchor['seed_ns']]
    attempted=[x for x in rows if x['attempted']];assert attempted
    groups={}
    for arm in ('fixed','causal'):
        accepted=[x for x in attempted if x[arm]['status']=='accepted']
        ts=[x['stamp_ns'] for x in accepted];assert ts==sorted(set(ts))
        groups[arm]=dict(accepted=len(accepted),attempted=len(attempted),dispositions=dict(collections.Counter(x[arm]['status'] for x in attempted)),
            accepted_low_tail_le_20pct=sum(x['tail_fraction']<=.2 for x in accepted),attempted_low_tail_le_20pct=sum(x['tail_fraction']<=.2 for x in attempted),
            accepted_tail_fraction=stats([x['tail_fraction'] for x in accepted]),
            edge_inclusive_outage_s=float(max(np.diff([anchor['seed_ns'],*ts,after[-1]['stamp_ns']]))/1e9),
            compute_ms=stats([x[arm]['compute_ms'] for x in attempted]))
    common=[x for x in attempted if all(x[a]['status']=='accepted' for a in ('fixed','causal'))]
    z=dict(stage='Map-4-B2',dataset=ds,map_case=case,map_sha256=wanted,model=ms,anchor=anchor,
        candidate_source='direct native IMU body, exact original source + causal ROS pair + byte-identical world XYZ',source_roster_sha256=sha(native/'native-body-roster.json'),
        native_body_count=len(recs),dispositions=dict(collections.Counter(x['status'] for x in rows)),groups=groups,
        common_accepted=len(common),common_delta=stats([delta(np.array(x['fixed']['T_map_imu']),np.array(x['causal']['T_map_imu']))['m'] for x in common]),
        shadow_delay_ms=250,tail_20pct_sensitivity_only=True,physical_frame_not_certified=True,no_reference_trajectory_access=True,
        covariance_certified=False,hf_factor_admission=False,formal_accuracy=False,promotion=False)
    with (out/'rows.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
    write(out/'report.json',z);print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
