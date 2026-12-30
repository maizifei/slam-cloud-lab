"""Independent exact-stamp deskew/odom qualification and immutable input roster.
No map/seed/truth access. Ambiguous or unmatched native epochs are not repaired."""
import bisect,collections,csv,hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def lines(p):return [json.loads(l) for l in p.open()]
def pose(v):
    x=np.array(v,float);assert x.shape==(7,) and np.isfinite(x).all() and abs(np.linalg.norm(x[3:])-1)<1e-4
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(x[3:]).as_matrix();T[:3,3]=x[:3];return T
def body(x,T):return (x.astype(np.float64)-T[:3,3])@T[:3,:3]
def qualified(out):
    r=read(out/'receipt.json');src=read(out/'raw-source.json');m=read(out/'full-lio-source-manifest.json')
    assert r['complete'] and r['smoke_pass'] and not any(r[k] for k in ('map_access','seed_access','reference_access'))
    assert r['counts']==m['counts'] and r['counts']=={'/livox/imu':src['imu_count'],'/livox/lidar':src['cloud_count']}
    assert r['native_binary_sha256']=='8d99cbb391d62437f54d6d3ec05062304d872cf8775a7475cdd0b6afca0cf4eb'
    assert r['upstream_config_sha256']=='fc8ac1871ae86d56fdb3eafe2a13d89a1e97651edb6fffdf5b927061e5c9d30e'
    old=read(out/'parent-source-manifest.json');assert all(m[k]==old[k] for k in ('catalog_sha256','sensor_index_sha256','counts','topics','source_parts'))
    cap=read(out/'world-capture.json');world=lines(out/'world-callbacks.jsonl');low=lines(out/'lio-odom.jsonl');high=lines(out/'imu-odom.jsonl')
    assert len(world)==cap['all_callbacks'] and sum(x['selected'] for x in world)==cap['retained']
    assert all(a['recv_mono_ns']<=b['recv_mono_ns'] for a,b in zip(world,world[1:]))
    assert all(a['stamp_ns']<b['stamp_ns'] and a['recv_mono_ns']<=b['recv_mono_ns'] for a,b in zip(high,high[1:]))
    for x in low+high:
        assert x['frame']=='world' and x['child']=='';pose(x['pose'])
    bylow=collections.defaultdict(list);bycloud=collections.Counter()
    for x in low:bylow[x['stamp_ns']].append(x)
    for x in world:bycloud[x['stamp_ns']]+=1
    with (out/'raw-cloud-epochs.csv').open() as f:srcrows=list(csv.DictReader(f))
    ends=sorted((int(x['native_filtered_end_ns']),x) for x in srcrows if x['native_filtered_end_ns']!='')
    endtimes=[x[0] for x in ends]
    with (out/'cloud-sends.csv').open() as f:sends=list(csv.DictReader(f))
    assert [(int(x['stamp_ns']),int(x['bag_ns'])) for x in sends]==[(int(x['header_ns']),int(x['bag_ns'])) for x in srcrows]
    send_by_src={int(x['seq']):int(y['sent_mono_ns']) for x,y in zip(srcrows,sends)}
    roster=[];reasons=collections.Counter();all_pairs=collections.Counter();selected=set()
    bdir=out/'imu_scans';bdir.mkdir()
    for x in world:
        t=x['stamp_ns'];i=bisect.bisect_left(endtimes,t-2000);j=bisect.bisect_right(endtimes,t+2000)
        reason='qualified'
        if bycloud[t]!=1 or len(bylow[t])>1:reason='ambiguous_native_stamp'
        elif not bylow[t]:reason='missing_exact_pose'
        elif j-i!=1:reason='unmatched_or_ambiguous_raw_end'
        else:
            end,raw=ends[i];p=bylow[t][0]
            # Require raw message send before both native outputs; no clock rewrite.
            if min(p['recv_mono_ns'],x['recv_mono_ns'])<send_by_src[int(raw['seq'])]:reason='source_not_yet_received'
            elif int(raw['native_filtered_points'])!=x['points']:reason='native_filtered_count_mismatch'
        all_pairs[reason]+=1
        if not x['selected']:continue
        assert x['bin'] not in selected;selected.add(x['bin']);reasons[reason]+=1
        fp=out/'world_scans'/x['file'];assert sha(fp)==x['xyz_sha256']
        rec=dict(bin=x['bin'],stamp_ns=t,cloud_receive_ns=x['recv_mono_ns'],reason=reason,points=x['points'],world_xyz_sha256=x['xyz_sha256'])
        if reason=='qualified':
            T=pose(p['pose']);xyz=np.fromfile(fp,dtype='<f4').reshape(-1,3);assert len(xyz)==x['points']
            local=body(xyz,T).astype('<f4')
            err=np.max(abs(local.astype(float)@T[:3,:3].T+T[:3,3]-xyz))
            assert err<1e-4 and np.isfinite(local).all()
            dest=bdir/f'{x["bin"]}.xyz';dest.write_bytes(local.tobytes())
            rec.update(pose_xyzw=p['pose'],pose_receive_ns=p['recv_mono_ns'],available_mono_ns=max(p['recv_mono_ns'],x['recv_mono_ns']),
                original_seq=int(raw['seq']),original_header_ns=int(raw['header_ns']),original_bag_ns=int(raw['bag_ns']),
                native_end_delta_ns=t-end,original_cdr_sha256=raw['cdr_sha256'],imu_xyz_file=dest.name,imu_xyz_sha256=sha(dest),
                transform_roundtrip_max_m=float(err))
        roster.append(rec)
    assert sum(all_pairs.values())==len(world) and sum(reasons.values())==len(roster)
    # Full source-second denominator from first native output through last
    # original filtered end; missing bins stay missing, never replaced.
    origin=cap['source_time_origin_ns'];assert origin is not None
    bybin=collections.defaultdict(list)
    for t,_ in ends:
        if t>=origin:bybin[(t-origin)//10**9].append(t)
    maxbin=max([*bybin,*selected])
    for b in range(maxbin+1):
        if b in selected:continue
        reason='no_native_cloud_in_source_bin' if b in bybin else 'no_raw_scan_in_time_bin'
        reasons[reason]+=1
        roster.append(dict(bin=b,stamp_ns=bybin[b][0] if b in bybin else origin+b*10**9,reason=reason,points=0,
                           diagnostic_missing_bin_only=True,not_a_native_pose_epoch=True))
    roster.sort(key=lambda x:x['bin'])
    assert [r['bin'] for r in roster]==list(range(maxbin+1)) and sum(reasons.values())==len(roster)
    write(out/'roster.json',roster)
    report=dict(stage='Map-4-A2',dataset=m['dataset'],all_native_cloud_callbacks=len(world),low_pose_callbacks=len(low),
        all_cloud_epoch_dispositions=dict(all_pairs),retained_dispositions=dict(reasons),selected_bins=len(selected),source_second_bins=len(roster),
        high_pose_callbacks=len(high),same_stamp_only=True,source_scan_end_tolerance_ns=2000,exact_raw_end_point_count=True,
        all_raw_input_counts_equal_parent=True,all_raw_source_stream_hashes_equal_parent=True,
        no_reference_or_seed=True,gnss=False,native_source_qualified_for_diagnostic_match=reasons['qualified']>=3,
        physical_extrinsic_certified=False,raw_imu_si_certified=False,hf_factor_admission=False,promotion=False)
    write(out/'A2-report.json',report);print(report,flush=True)
    # Keep diagnostic partial output even if few qualify; no downstream matching when fewer than 3.
    assert report['native_source_qualified_for_diagnostic_match']
if __name__=='__main__':qualified(Path(sys.argv[1]))
