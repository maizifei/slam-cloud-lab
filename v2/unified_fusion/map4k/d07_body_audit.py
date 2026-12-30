"""Validate trace body/world and original converted CustomMsg timing/point count.
No transformation recovered from query reference; keep every sampled disposition.
"""
import collections,csv,json,math,sqlite3,hashlib,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def q(t):
    s,n=divmod(int(t),10**9);v=float(s)+float(n)*1e-9;sec=math.floor(v);return sec*10**9+int((v-sec)*1e9)
def main(root):
    r=read(root/'native-receipt.json');s=read(root/'smoke.json');src=read(root/'query-report.json')
    assert r['trace_only_native_instrument'] and not any(r[k] for k in ('reference','map','gnss')) and read(root/'view-after.json')['exact']
    assert s['scans']==8221 and s['imu']==164451
    tr=root/'native_trace';rows=list(csv.reader((tr/'native-output.csv').open()));assert len(rows)>.95*8222 and all(len(x)==35 for x in rows)
    init=np.loadtxt(tr/'native-init.csv',delimiter=',');assert init.shape==(11,) and np.isfinite(init).all() and init[2]>0 and abs(init[1]*init[2]-init[-1])<1e-5
    sends=list(csv.DictReader((root/'cloud-sends.csv').open()));assert len(sends)==s['scans']
    byraw=collections.defaultdict(list);low=collections.defaultdict(list);world=collections.defaultdict(list)
    for x in sends:
        if x['filtered_end_ns']:byraw[(q(int(x['stamp_ns'])),int(x['filtered_end_ns']),int(x['filtered_points']))].append(x)
    for x in map(json.loads,(root/'lio-odom.jsonl').open()):low[x['stamp_ns']].append(x)
    for x in map(json.loads,(root/'world-callbacks.jsonl').open()):world[x['stamp_ns']].append(x)
    assert sum(map(len,low.values()))==r['lio_outputs']
    with sqlite3.connect((root/'normalized-imu.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        im=[q(t) for t, in db.execute('SELECT stamp_ns FROM packets ORDER BY seq')]
    assert len(im)==s['imu'];im=set(im)
    cnt=collections.Counter();why=collections.Counter();roster=[];err=[];max_qerr=0.;count=collections.Counter(int(a[3]) for a in rows)
    for i,a in enumerate(rows):
        seq,b,keep,t,start,end,nimu,first,last,p0,p1,n,tail,pre=map(int,a[:14]);assert seq==i and n>0 and 0<=tail<=n and 0<=pre<=n
        v=np.array(a[14:],float);assert np.isfinite(v).all();R=v[:9].reshape(3,3);p=v[9:12];assert np.linalg.det(R)>0
        pairs=byraw[(start,end,n)];cnt['unique_source']+=len(pairs)==1;cnt['real_imu_state_epoch']+=t in im
        if not keep:continue
        B=np.fromfile(tr/f'body-{seq}.xyz',dtype='<f4').reshape(-1,3);W=np.fromfile(tr/f'world-{seq}.xyz',dtype='<f4').reshape(-1,3)
        assert len(B)==len(W)==n and np.isfinite(B).all() and np.isfinite(W).all()
        e=float(np.max(abs(B.astype(float)@R.T+p-W)));assert e<2e-4,(seq,e);err.append(e)
        z=dict(index=seq,bin=b,stamp_ns=t,source_scan_start_ns=start,source_filtered_end_ns=end,points=n,tail_fraction=tail/n,source_candidates=len(pairs),native_body_sha256=sha(tr/f'body-{seq}.xyz'),native_world_sha256=sha(tr/f'world-{seq}.xyz'),rotation_orthogonality_fro=float(np.linalg.norm(R.T@R-np.eye(3))))
        reason='qualified'
        if len(pairs)!=1:reason='ambiguous_source'
        elif count[t]!=1 or len(low[t])!=1 or len(world[t])!=1:reason='nonunique_ros_epoch'
        elif t not in im:reason='not_real_imu_epoch'
        elif tail/n>.2:reason='native_uncompensated_tail'
        else:
            l=low[t][0];w=world[t][0];raw=pairs[0]
            assert l['frame']==w['frame']=='world' and l['child']==''
            a=np.asarray(l['pose']);qe=float(np.linalg.norm(R-Rotation.from_quat(a[3:]).as_matrix()));max_qerr=max(qe,max_qerr)
            assert abs(np.linalg.norm(a[3:])-1)<=.002
            if min(l['recv_mono_ns'],w['recv_mono_ns'])<int(raw['sent_mono_ns']):reason='not_causal_source'
            elif w['points']!=n or w['xyz_sha256']!=z['native_world_sha256']:reason='world_hash_or_count_mismatch'
            else:
                release=max(l['dispatch_bag_ns'],w['dispatch_bag_ns'])
                if not 0<=release-t<=400_000_000:reason='source_dispatch_age'
                else:z.update(original_seq=int(raw['seq']),original_CDR_sha256=raw['source_cdr_sha256'],converted_CDR_sha256=raw['custom_cdr_sha256'],world_callback_sha256=w['xyz_sha256'],
                    source_release_ns=release,raw_pose=l['pose'],native_R_vs_normalized_quat_fro=qe,same_epoch_causal_ros_pair=True,published_world_xyz_byte_equal=True)
        z['reason']=reason;why[reason]+=1;roster.append(z)
    assert len(roster)>20 and len(roster)==len(err)
    write(root/'native-body-roster.json',roster)
    rep=dict(stage='Map-4K-D07-native-body',dataset='D07',native_rows=len(rows),unique_source_pairs=int(cnt['unique_source']),real_imu_state_epochs=int(cnt['real_imu_state_epoch']),selected=len(roster),qualified=int(why['qualified']),dispositions=dict(why),
        native_body_to_world_max_m=max(err),native_R_vs_normalized_quaternion_max_fro=max_qerr,native_init_mean_acc_norm=float(init[1]),native_internal_scale=float(init[2]),native_gravity_norm=float(init[-1]),
        qualified_for_shadow=bool(cnt['unique_source']>=.95*len(rows) and why['qualified']>=max(20,.8*len(roster))),source_only=True,native_body_geometry=True,physical_calibration_certified=False,hf_factor_admission=False,formal_accuracy=False,promotion=False)
    write(root/'native-body-report.json',rep);print(json.dumps(rep,indent=2),flush=True)
    assert rep['qualified_for_shadow']
if __name__=='__main__':main(Path(sys.argv[1]))
