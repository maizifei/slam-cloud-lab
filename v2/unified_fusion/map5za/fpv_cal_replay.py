"""FPV2 controlled hypothesis replays. Frozen HF core/runtime, fixed W score.
Clock arm modifies ONLY NavSatFix header stamp by -0.2 s; record timestamp
and all other bytes unchanged, explicit derived CDR receipt. No calibration claim."""
import hashlib,sqlite3,struct,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5xyz'))
import replay_next as previous
a=previous.a;p=previous.p;old=previous.old
I,L,G=a.I,a.L,a.G
def lock(name,root):a.lock(name,root,H/'INPUT_LOCK.json')
ARMS=('lever','clock','clock-lever','xy-floor1','clock-lever-xy-floor1')
def shifted(b,ns):
    t=p.epoch(b)+ns;s,n=divmod(t,10**9);z=b[:4]+struct.pack('<iI',s,n)+b[12:]
    assert p.epoch(z)==t and b[:4]==z[:4] and b[12:]==z[12:]
    return z
def prep(case,src,g,uc,un,out):
    assert case in ARMS
    a.lock('map5R-FPV2-G-native-HF-control',g,U/'map5st/INPUT_LOCK.json')
    for scene,r in [('campus',uc),('north',un)]:lock('map5UR1-FPV2-'+scene+'-georeference-sensitivity',r)
    c=p.read(uc/'report.json');n=p.read(un/'report.json')
    for r in (c,n):
        assert r['old_thresholds_met'] and not r['formal_admission'] and r['hypothesis_not_calibration']
        assert r['selected_by_train_objective_only']['offset_s']==.2
    cp=c['selected_by_train_objective_only'];np_=n['selected_by_train_objective_only']
    assert np.linalg.norm(np.array(cp['lever_imu_m'])-np.array(np_['lever_imu_m']))<.01
    old.control.prep('G-native',src,out)
    base=p.read(g/'arm/input.json');assert p.read(out/'input.json')==base and a.R.sha(out/'core.yaml')==a.R.sha(g/'arm/core.yaml')
    delta={};offset=-200_000_000 if 'clock' in case else 0
    if 'lever' in case:delta['antenna']=cp['lever_imu_m']
    if 'xy-floor1' in case:delta['min_sigma']=[1.,1.,.06]
    previous.change(out,delta)
    if offset:
        db,=(out/'bag').glob('*.db3')
        before=list(p.rows(out/'bag'));assert p.fingerprint(before)==base
        receipts=[]
        with sqlite3.connect(db) as conn:
            rows=list(conn.execute("SELECT m.id,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? ORDER BY m.timestamp,m.id",(G,)))
            assert len(rows)==209
            for mid,r,b in rows:
                z=shifted(b,offset)
                conn.execute("UPDATE messages SET data=? WHERE id=?",(z,mid))
                receipts.append(dict(record_ns=r,original_header_ns=p.epoch(b),derived_header_ns=p.epoch(z),original_cdr_sha256=hashlib.sha256(b).hexdigest(),derived_cdr_sha256=hashlib.sha256(z).hexdigest()))
        after=list(p.rows(out/'bag'));expect=[(n,r,shifted(b,offset) if n==G else b) for n,r,b in before]
        assert after==expect
        q=p.fingerprint(after)
        assert all(q[k]==base[k] for k in (I,L)) and q[G]['count']==base[G]['count'] and q[G]['header_ns']==[t+offset for t in base[G]['header_ns']]
        p.write(out/'gnss-clock-delta.json',receipts);p.write(out/'input.json',q)
    else:assert p.fingerprint(p.rows(out/'bag'))==base
    r=p.read(out/'source-plan.json');r.update(case=case,config_delta=delta,clock_header_delta_ns=offset,clock_sign='U fit evaluates GNSS at map t+0.2; derived GNSS header is original minus 0.2',source_bag_fingerprints=p.compact(base),installed_bag_fingerprints=p.compact(p.read(out/'input.json')),gnss_original_payload_except_stamp_exact=True,gnss_delivery_record_times_exact=True,original_GNSS_CDR_exact=offset==0,GNSS_lever_arm_zero_historical_candidate='lever' not in case,calibration_hypothesis_only=True,hypothesis_map='campus train only, north corroboration not independent',old_min_span_5m=True,formal_accuracy=False,promotion=False)
    p.write(out/'source-plan.json',r)
def check(case,out,h,g,w):
    a.lock('map5R-FPV2-H-HF-control',h,U/'map5st/INPUT_LOCK.json')
    a.lock('map5R-FPV2-G-native-HF-control',g,U/'map5st/INPUT_LOCK.json')
    a.lock('map5W-FPV2-five-arm-reference-diagnostic',w,U/'map5xyz/INPUT_LOCK.json')
    r,tr,lio=previous.audit(out,False);ht=a.track(h/'arm/run/hf_local.tum');gt=a.track(g/'arm/run/hf_local.tum')
    assert np.array_equal(lio,a.track(h/'arm/run/lio_local.tum')) and np.array_equal(ht[:,0],tr[:,0])
    metrics,rows,base=previous.score(tr,ht,gt,w)
    r.update(stage='completed',case=case,common_W_reference_metrics=metrics,unchanged_W_baselines=base,no_new_reference_fit=True,diagnostic_reference_only=True,clock_correction_not_calibrated=True,score_GNSS_boundary_fixed_to_original_W=True)
    p.write(out/'score-rows.json',rows);p.write(out/'report.json',r);print(r,flush=True)
if __name__=='__main__':
    mode,*z=sys.argv[1:]
    if mode=='replay':old.replay(Path(z[0]))
    else:globals()[mode](z[0],*map(Path,z[1:]))
