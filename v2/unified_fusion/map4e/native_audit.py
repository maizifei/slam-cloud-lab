"""Native direct body/rotation/epoch qualification; no map, no reference."""
import collections,csv,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from common import read,write,sha,lines,stats
def q(t):
    s,n=divmod(int(t),10**9);v=float(s)+float(n)*1e-9
    sec=math.floor(v);return sec*10**9+int((v-sec)*1e9)
def main(ds,root):
    r=read(root/'receipt.json');assert r['dataset']==ds and r['complete'] and r['smoke_pass'] and not any(r[k] for k in ('map_access','seed_access','reference_access'))
    old=read(root/'parent-source-manifest.json');m=read(root/'full-lio-source-manifest.json')
    assert r['tape_sha256']==old['tape_sha256']==m['tape_sha256'] and old['counts']==m['counts']==r['counts']
    src=read(root/'raw-source.json');tr=root/'native_trace';init=np.loadtxt(tr/'native-init.csv',delimiter=',');assert init.shape==(11,) and np.isfinite(init).all() and init[0]>=50 and init[2]>0
    assert abs(init[2]*init[1]-init[-1])<1e-5
    # CSV: 14 discrete source/point fields, exact R and p, native velocity/bias.
    rows=list(csv.reader((tr/'native-output.csv').open()));assert rows and all(len(x)==35 for x in rows)
    raw=list(csv.DictReader((root/'raw-cloud-epochs.csv').open()));sends=list(csv.DictReader((root/'cloud-sends.csv').open()))
    assert len(raw)==len(sends)==m['counts']['/livox/lidar']
    byraw=collections.defaultdict(list)
    for a,b in zip(raw,sends):
        assert (a['header_ns'],a['bag_ns'])==(b['stamp_ns'],b['bag_ns'])
        if a['native_filtered_end_ns']:byraw[(q(a['header_ns']),int(a['native_filtered_end_ns']),int(a['native_filtered_points']))].append((a,b))
    world=lines(root/'world-callbacks.jsonl');low=lines(root/'lio-odom.jsonl')
    bylow=collections.defaultdict(list);byworld=collections.defaultdict(list)
    for x in low:bylow[x['stamp_ns']].append(x)
    for x in world:byworld[x['stamp_ns']].append(x)
    allstamp=collections.Counter(int(x[3]) for x in rows);records=[];rot_err=[];roundtrip=[];qerr=[];tail=[];source_count=0
    for i,a in enumerate(rows):
        s,b,keep,t,start,end,nimu,first,last,prop_first,prop_last,n,tailn,beforen=map(int,a[:14]);assert s==i and n>0 and 0<=tailn<=n and 0<=beforen<=n
        v=np.array(a[14:],float);assert np.isfinite(v).all();R=v[:9].reshape(3,3);p=v[9:12];vel=v[12:15];bg=v[15:18];ba=v[18:21]
        ort=float(np.linalg.norm(R.T@R-np.eye(3)));rot_err.append(ort);assert np.linalg.det(R)>0
        tail.append(tailn/n);pair=byraw[(start,end,n)];source_count+=len(pair)==1
        z=dict(index=s,bin=b,stamp_ns=t,scan_start_quantized_ns=start,scan_end_ns=end,consumed_imu=nimu,imu_first_ns=first,imu_last_ns=last,prop_first_ns=prop_first,prop_last_ns=prop_last,points=n,
          native_matrix_orthogonality_fro=ort,uncompensated_tail_points=tailn,before_first_prop_points=beforen,source_candidates=len(pair),selected=bool(keep),R_world_imu=R.tolist(),p_world_imu=p.tolist(),velocity=vel.tolist(),bg=bg.tolist(),ba=ba.tolist())
        if len(pair)==1:z.update(original_seq=int(pair[0][0]['seq']),original_header_ns=int(pair[0][0]['header_ns']),original_cdr_sha256=pair[0][0]['cdr_sha256'])
        if keep:
            B=np.fromfile(tr/f'body-{s}.xyz',dtype='<f4').reshape(-1,3);W=np.fromfile(tr/f'world-{s}.xyz',dtype='<f4').reshape(-1,3);assert len(B)==len(W)==n and np.isfinite(B).all() and np.isfinite(W).all()
            err=float(np.max(abs(B.astype(float)@R.T+p-W)));roundtrip.append(err);assert err<2e-4,(s,err)
            z.update(native_body_sha256=sha(tr/f'body-{s}.xyz'),native_world_sha256=sha(tr/f'world-{s}.xyz'),body_to_world_max_m=err)
            if allstamp[t]==1 and len(bylow[t])==1 and len(byworld[t])==1 and len(pair)==1:
                l=bylow[t][0];w=byworld[t][0];assert l['frame']==w['frame']=='world' and w['points']==n
                if min(l['recv_mono_ns'],w['recv_mono_ns'])>=int(pair[0][1]['sent_mono_ns']):
                    z['same_epoch_causal_ros_pair']=True
                    if w['selected']:
                        z['published_world_xyz_byte_equal']=sha(root/'world_scans'/w['file'])==z['native_world_sha256']
                        assert z['published_world_xyz_byte_equal']
                    x=np.array(l['pose'],float);Q=Rotation.from_quat(x[3:]).as_matrix();qe=float(np.linalg.norm(R-Q));qerr.append(qe);z['raw_R_vs_normalized_quaternion_fro']=qe
        records.append(z)
    sampled=[x for x in records if x['selected']];paired=[x for x in sampled if x.get('same_epoch_causal_ros_pair')];exact=[x for x in paired if x.get('published_world_xyz_byte_equal')]
    assert len(sampled)>=3 and len(exact)>=3 and source_count>=.95*len(records)
    write(root/'native-body-roster.json',records)
    report=dict(stage='Map-4-B1',dataset=ds,native_trace_rows=len(rows),unique_raw_scan_pairs=source_count,selected=len(sampled),same_epoch_causal_pairs=len(paired),published_world_xyz_byte_equal=len(exact),
        native_body_to_actual_world_max_m=max(roundtrip),matrix_orthogonality=stats(rot_err),raw_R_vs_normalized_quaternion=stats(qerr),native_uncompensated_tail_fraction=stats(tail),
        init_imu_count=int(init[0]),init_raw_mean_norm=float(init[1]),native_adaptive_accel_scale=float(init[2]),init_mean_accel_raw=init[3:6].tolist(),init_mean_gyro=init[6:9].tolist(),native_gravity_norm=float(init[-1]),
        init_last_imu_epoch_s=float(init[-2]),native_body_geometry_observed=True,raw_tape_identity_verified=True,all_output_source_pairs_certified=False,not_a_certified_physical_extrinsic=True,source_output_semantics_state_time=True,
        changed_diagnostic_binary=True,trajectory_equivalence_not_asserted=True,map_factor_admission=False,formal_accuracy=False,promotion=False)
    write(root/'B1-report.json',report);print(report,flush=True)
if __name__=='__main__':main(sys.argv[1],Path(sys.argv[2]))
