"""Recover source identity of immutable A2 native callbacks, not restamp data.
Super-LIO c13c5de2: ROSWrapper::sync_measure only pops IMU <= filtered scan end;
ESKF::Predict sets current_time_ from the last consumed IMU. Output uses that
state timestamp for both odom and world cloud, not the filtered scan end.
"""
import bisect,collections,csv,hashlib,json,math,sqlite3,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent; U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt
sys.path.insert(0,str(U/'map4b'))
from audit import read,write,lines,sha
NORM_LIMIT=2e-3 # previously used recorded HF pose input contract; diagnostic only
def quantized(t):
    s,n=divmod(int(t),10**9);v=float(s)+float(n)*1e-9
    sec=math.floor(v);return sec*10**9+int((v-sec)*1e9)
def normalized(v):
    a=np.array(v,float);assert a.shape==(7,) and np.isfinite(a).all()
    norm=np.linalg.norm(a[3:]);e=abs(norm-1)
    assert e<=NORM_LIMIT and norm>0
    a[3:]/=norm
    return a,float(e)
def verify_imu(archive):
    src=read(archive/'raw-source.json');m=read(archive/'full-lio-source-manifest.json')
    rows=list(csv.DictReader((archive/'raw-imu.csv').open()));h=hashlib.sha256()
    with sqlite3.connect((archive/'raw-imu.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for i,(seq,topic,t,b,data) in enumerate(db.execute('SELECT seq,topic,stamp_ns,bag_ns,data FROM packets ORDER BY seq')):
            x=rows[i];assert (t,b)==(int(x['stamp_ns']),int(x['bag_ns'])) and topic=='/livox/imu'
            h.update(f'{seq}:{topic}:{t}:{b}\n'.encode());h.update(hashlib.sha256(data).digest())
        assert i+1==len(rows)==m['counts'][topic]==src['imu_count']
    assert h.hexdigest()==src['imu_cdr_stream_sha256']
    a=np.array([int(x['stamp_ns']) for x in rows],np.int64)
    assert np.all(np.diff(a)>0);return rows,a
def native_inputs(ds,archive):
    lock=read(H/'ARTIFACT_LOCK.json')[f'map4-A2-{ds}-native']
    receipt.tree(lock,archive)
    r=read(archive/'receipt.json');m=read(archive/'full-lio-source-manifest.json');old=read(archive/'parent-source-manifest.json')
    assert r['dataset']==ds and r['complete'] and r['smoke_pass']
    assert r['native_binary_sha256']=='8d99cbb391d62437f54d6d3ec05062304d872cf8775a7475cdd0b6afca0cf4eb'
    assert r['upstream_config_sha256']=='fc8ac1871ae86d56fdb3eafe2a13d89a1e97651edb6fffdf5b927061e5c9d30e'
    assert r['tape_sha256']==m['tape_sha256']==old['tape_sha256']
    assert all(m[k]==old[k] for k in ('catalog_sha256','sensor_index_sha256','counts','topics','source_parts'))
    assert not any(r[k] for k in ('map_access','reference_access','seed_access'))
    return r,m
def main(ds,archive,out):
    out.mkdir(parents=True,exist_ok=True);before=receipt.tree_info(archive)
    r,m=native_inputs(ds,archive);imu,rawimu=verify_imu(archive)
    it=np.array([quantized(t) for t in rawimu],np.int64);assert np.all(np.diff(it)>0)
    low=lines(archive/'lio-odom.jsonl');high=lines(archive/'imu-odom.jsonl');world=lines(archive/'world-callbacks.jsonl')
    assert len(low)==r['lio_outputs'] and len(high)==r['imu_outputs'] and len(low)==len(world)
    assert all(x['frame']=='world' and x['child']=='' for x in low+high)
    hi=np.array([x['stamp_ns'] for x in high],np.int64);assert np.all(np.diff(hi)>0)
    assert set(hi).issubset(set(rawimu))
    for stream in (low,high,world):assert all(a['recv_mono_ns']<=b['recv_mono_ns'] for a,b in zip(stream,stream[1:]))
    ln=[normalized(x['pose']) for x in low];hn=[normalized(x['pose']) for x in high]
    assert max(e for _,e in hn)<1e-4
    raw=list(csv.DictReader((archive/'raw-cloud-epochs.csv').open()));sent=list(csv.DictReader((archive/'cloud-sends.csv').open()))
    assert len(raw)==len(sent)==m['counts']['/livox/lidar']
    assert [(int(x['header_ns']),int(x['bag_ns'])) for x in raw]==[(int(x['stamp_ns']),int(x['bag_ns'])) for x in sent]
    # Derived from source code, no tolerance widening or nearest-cloud selection.
    # Latest actual IMU <= each reconstructed filtered end + exact point count.
    by=collections.defaultdict(list);all_ends=[]
    for x,y in zip(raw,sent):
        if not x['native_filtered_end_ns']:continue
        end=int(x['native_filtered_end_ns']);all_ends.append(end)
        i=int(np.searchsorted(it,end,'right'))-1
        if i>=0:
            by[(int(it[i]),int(x['native_filtered_points']))].append((x,y,i))
    bylow=collections.defaultdict(list)
    for x,(v,e) in zip(low,ln):bylow[x['stamp_ns']].append((x,v,e))
    counts=collections.Counter(x['stamp_ns'] for x in world);reasons=collections.Counter();sel=collections.Counter();roster=[];pairs=[];last=-1
    dst=out/'pose_centered_scans';dst.mkdir()
    for x in world:
        t=x['stamp_ns'];assert x['frame']=='world';k=(t,x['points']);cand=by[k]
        reason='qualified'
        if counts[t]!=1 or len(bylow[t])!=1:reason='ambiguous_native_stamp'
        elif len(cand)!=1:reason='missing_or_ambiguous_source_state_pair'
        else:
            raw,sent,i=cand[0];p,v,e=bylow[t][0];end=int(raw['native_filtered_end_ns']);seq=int(raw['seq'])
            if seq<=last:reason='nonmonotonic_source'
            elif min(x['recv_mono_ns'],p['recv_mono_ns'])<int(sent['sent_mono_ns']):reason='raw_cloud_not_sent'
            else:
                assert it[i]==t and t<=end and (i+1==len(it) or it[i+1]>end)
                assert int(raw['native_filtered_points'])==x['points']
                last=seq
                pairs.append(dict(stamp_ns=t,original_seq=seq,raw_imu_stamp_ns=int(rawimu[i]),raw_filtered_end_ns=end,
                    filtered_end_minus_state_ns=end-t,native_points=x['points'],raw_cdr_sha256=raw['cdr_sha256'],
                    source_send_mono_ns=int(sent['sent_mono_ns']),cloud_receive_ns=x['recv_mono_ns'],pose_receive_ns=p['recv_mono_ns'],
                    quaternion_norm_error=e))
        reasons[reason]+=1
        if not x['selected']:continue
        sel[reason]+=1;fp=archive/'world_scans'/x['file'];assert sha(fp)==x['xyz_sha256']
        z=dict(bin=x['bin'],stamp_ns=t,reason=reason,points=x['points'],world_xyz_sha256=x['xyz_sha256'],cloud_receive_ns=x['recv_mono_ns'])
        if reason=='qualified':
            R=Rotation.from_quat(v[3:]).as_matrix();xyz=np.fromfile(fp,dtype='<f4').reshape(-1,3);assert len(xyz)==x['points'] and np.isfinite(xyz).all()
            centered=((xyz.astype(float)-v[:3])@R).astype('<f4')
            err=float(np.max(abs(centered.astype(float)@R.T+v[:3]-xyz)))
            assert err<1e-4
            dest=dst/(str(x['bin'])+'.xyz');dest.write_bytes(centered.tobytes())
            z.update(pose_xyzw=v.tolist(),pose_raw_xyzw=p['pose'],quaternion_norm_error=e,pose_receive_ns=p['recv_mono_ns'],
              available_mono_ns=max(x['recv_mono_ns'],p['recv_mono_ns']),original_seq=seq,original_header_ns=int(raw['header_ns']),
              original_bag_ns=int(raw['bag_ns']),raw_imu_stamp_ns=int(rawimu[i]),raw_filtered_end_ns=end,state_epoch_preserved=True,
              original_cdr_sha256=raw['cdr_sha256'],centered_xyz_file=dest.name,centered_xyz_sha256=sha(dest),roundtrip_max_m=err,
              frame='pose_centered_native_world_geometry_not_certified_imu_cloud')
        roster.append(z)
    cap=read(archive/'world-capture.json');origin=cap['source_time_origin_ns'];selected={x['bin'] for x in roster}
    assert len(selected)==len(roster)==cap['retained']
    bybin=collections.defaultdict(list)
    for end in all_ends:
        if end>=origin:bybin[(end-origin)//10**9].append(end)
    for b in range(max([*bybin,*selected])+1):
        if b in selected:continue
        reason='no_native_cloud_in_source_bin' if b in bybin else 'no_raw_scan_in_time_bin';sel[reason]+=1
        roster.append(dict(bin=b,stamp_ns=bybin[b][0] if b in bybin else origin+b*10**9,reason=reason,points=0,not_a_native_pose_epoch=True))
    roster.sort(key=lambda x:x['bin']);assert [x['bin'] for x in roster]==list(range(len(roster)))
    write(out/'roster.json',roster);write(out/'state-source-pairs.json',pairs)
    for name in ('receipt.json','imu-odom.jsonl','lio-odom.jsonl','raw-source.json'):
        import shutil
        shutil.copyfile(archive/name,out/name);assert sha(archive/name)==sha(out/name)
    er=np.array([x[1] for x in ln]);de=np.array([z['filtered_end_minus_state_ns'] for z in pairs])
    assert receipt.tree_info(archive)==before and reasons['qualified']==len(pairs)
    report=dict(stage='Map-4-A2-R1',dataset=ds,original_run=52663212015,original_failure_preserved=True,archive_tree_exact=True,native_replay_repeated=False,
       native_clouds=len(world),native_low_poses=len(low),native_high_poses=len(high),all_dispositions=dict(reasons),selected_dispositions=dict(sel),
       total_source_second_bins=len(roster),native_selected_bins=len(selected),state_to_filtered_end_ms_quantiles=np.quantile(de/1e6,[0,.5,.95,1]).tolist(),
       low_quaternion_norm_error_max=float(er.max()),old_norm_limit=1e-4,old_norm_limit_violation_count=int((er>=1e-4).sum()),diagnostic_norm_limit=NORM_LIMIT,
       raw_pose_unchanged=True,only_normalized_pose_used_for_centered_geometry=True,all_states_unchanged=True,
       raw_imu_CDR_stream_verified=True,exact_source_stamp_and_point_count=True,source_receive_causal=True,
       frame='pose_centered_native_world_geometry_not_certified_imu_cloud',native_source_qualified_for_diagnostic_match=sel['qualified']>=3,
       independent_dense_body_and_rotation_matrix_not_available=True,hf_factor_admission=False,promotion=False)
    write(out/'A2-report.json',report);print(report,flush=True)
    assert report['native_source_qualified_for_diagnostic_match'] and reasons['qualified']+reasons['ambiguous_native_stamp']==len(world)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
