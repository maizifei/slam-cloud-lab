"""Independent GLIM scorer, exact converter-frame keys and <=1ms header equivalence."""
import csv,json,sys
from collections import Counter
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2d_geometry import sha,write
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def quant(v):return [float(x) for x in np.percentile(v,[50,95,99,100])] if len(v) else None
def main(ev,run,out):
    out.mkdir(exist_ok=True);r=json.loads((run/'receipt.json').read_text());m=json.loads((ev/'manifest.json').read_text())
    assert r['source_manifest_sha256']==sha(ev/'manifest.json') and r['dataset']==m['dataset']
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    expected={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(ev/'clouds.csv') if int(x['stamp_ns'])>=r['seed_stamp_ns']}
    eligible=set(expected)&set(ref)
    inv=rows(run/'cloud-inventory.csv');assert sha(run/'cloud-inventory.csv')==r['cloud_inventory_sha256']
    original={int(x['stamp_ns']):int(x['bag_ns']) for x in inv};assert original==expected and len(original)==len(inv)
    lookup={int(x['normalized_ns']):int(x['stamp_ns']) for x in inv};assert len(lookup)==len(inv)
    native=run/'native';frames=native/'frames.csv';traj=native/'traj_localization.txt'
    status={};duplicates=0;unexpected=0
    if frames.exists():
        assert sha(frames)==r['frames.csv_sha256']
        for x in rows(frames):
            t=int(x['stamp_ns'])
            if t not in lookup or t in status:unexpected+=1;continue
            status[t]=x
    est={};unmatched=0;badrows=0;seedrows=0;offset_rejected=0
    if traj.exists():
        assert sha(traj)==r['traj_localization.txt_sha256']
        for line in traj.read_text().splitlines():
            if not line.strip() or line.lstrip().startswith('#'):continue
            f=line.split()
            if len(f)!=8:badrows+=1;continue
            t=int(Decimal(f[0])*Decimal(1_000_000_000));p=np.array(list(map(float,f[1:])))
            if not np.isfinite(p).all() or abs(np.linalg.norm(p[3:])-1)>.01:badrows+=1;continue
            if t not in lookup or t not in status:unmatched+=1;continue
            q=lookup[t]
            if q==r['seed_stamp_ns']:seedrows+=1;continue
            if abs(t-q)>1_000_000:offset_rejected+=1;continue
            if q in est:duplicates+=1;continue
            # T_world_lidar = T_world_imu * inverse(T_lidar_imu)
            ext=np.asarray(r['nominal_T_lidar_imu']);rot=Rotation.from_quat(p[3:]);ri=Rotation.from_quat(ext[3:]).inv()
            Rwl=rot*ri;twl=p[:3]-Rwl.apply(ext[:3])
            est[q]=(np.r_[twl,Rwl.as_quat()],status[t]['state'])
    errors=[];angles=[];good=bad=track=track_good=0
    for t in sorted(eligible&set(est)):
        (p,st),q=est[t],ref[t];d=float(np.linalg.norm(p[:3]-q[:3]));a=float(np.degrees((Rotation.from_quat(q[3:]).inv()*Rotation.from_quat(p[3:])).magnitude()))
        errors.append(d);angles.append(a);c=d<=.15 and a<=2
        good+=int(c);bad+=int(d>.30 or a>5);track+=int(st.upper()=='TRACKING');track_good+=int(st.upper()=='TRACKING' and c)
    frame_states=Counter(x['state'] for x in status.values())
    stages={key:quant([float(x[key]) for x in status.values() if x.get(key) and np.isfinite(float(x[key]))]) for key in ('t_load_ms','t_preprocess_ms','t_odometry_ms')}
    result=dict(dataset=r['dataset'],method='GLIM CPU native offline',formal_accuracy=False,promotion=False,complete=r['complete'],
      native_returncode=r.get('returncode'),full_denominator=len(eligible),matched=len(errors),missing_expected=len(eligible)-len(errors),
      correct=good,danger=bad,tracking_matched=track,tracking_correct=track_good,seed_rows=seedrows,duplicate=duplicates,
      unexpected_frames=unexpected,unmatched=unmatched,invalid=badrows,normalized_offset_rejected=offset_rejected,
      association_tolerance_ns=1_000_000,frame_states=dict(frame_states),frames_recorded=len(status),raw_expected_clouds=len(expected),
      rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,p95_m=float(np.percentile(errors,95)) if errors else None,
      angle_p95_deg=float(np.percentile(angles,95)) if angles else None,stage_time_ms_p50_p95_p99_max=stages,
      wall_s=r.get('wall_s'),user_cpu_s=r.get('user_cpu_s'),system_cpu_s=r.get('system_cpu_s'),peak_rss_kib=r.get('peak_rss_kib'),
      qualification='native frame stamp exactly joins converter metadata; only header-equivalent within 1ms joins GT; no retiming, alignment or interpolation; seed excluded; nominal inverse extrinsic; offline')
    write(out/'result.json',result)
    assert r['complete'] and errors and not unexpected and not duplicates,'native gate or scoring not qualified; retain diagnostic result'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
