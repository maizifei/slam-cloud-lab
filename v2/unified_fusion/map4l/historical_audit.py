"""Old CDR digest mismatch vs exact decoded source roster: no claim of bit-identical old tapes."""
import hashlib,json,sqlite3,sys
from pathlib import Path
import numpy as np
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def imu_hash(p):
    h=hashlib.sha256();count=0
    with sqlite3.connect((p/'normalized-imu.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for seq,t,b,frame,raw in db.execute('SELECT seq,stamp_ns,bag_ns,frame,data FROM packets ORDER BY seq'):
            h.update(str((seq,t,b,frame)).encode());h.update(raw);count+=1
    return count,h.hexdigest()
def main(old,failed,source_j,source_k,adaptive,full,shadow,out):
    out.mkdir(exist_ok=True,parents=True);a=read(old/'arm/input.json');b=read(failed/'arm/input.json')
    I='/livox/imu';L='/lio/odom';assert a[I]==b[I] and a[L]['header_ns']==b[L]['header_ns'] and a[L]['count']==b[L]['count']==8214
    assert a[L]['sha256']!=b[L]['sha256']
    assert read(old/'arm/lio-roster.json')==read(failed/'arm/lio-roster.json')
    aj=imu_hash(source_j);ak=imu_hash(source_k);assert aj==ak
    x=[json.loads(l) for l in (source_j/'lio-odom.jsonl').open()];y=[json.loads(l) for l in (source_k/'lio-odom.jsonl').open()]
    assert [v['stamp_ns'] for v in x]==[v['stamp_ns'] for v in y]
    dx=np.array([v['pose'] for v in x])-np.array([v['pose'] for v in y])
    A=read(adaptive/'report.json');F=read(full/'report.json');R=read(shadow/'report.json')
    assert not R['bootstrap_qualified'] and R['bootstrap_attempts']==264 and R['shadow_attempted']==0
    report=dict(stage='Map-4L-historical-reconciliation',old_rebuild_imu_fingerprint_equal=True,old_rebuild_lio_stamp_pose_delivery_roster_equal=True,
        old_lio_fingerprint=a[L]['sha256'],rebuilt_lio_fingerprint=b[L]['sha256'],old_rebuild_lio_CDR_equal=False,
        old_CDR_bytes_not_archived=True,cause_not_proven='serialization/padding or another byte-level difference; do not relax original equality',
        trace_vs_old_source_imu_archive_equal=True,source_IMU_count=aj[0],source_IMU_stream_sha=aj[1],trace_vs_old_LIO_same_epochs=True,
        trace_vs_old_LIO_position_delta_rms_m=float(np.sqrt(np.mean(np.sum(dx[:,:3]**2,axis=1)))),trace_vs_old_LIO_max_position_delta_m=float(np.linalg.norm(dx[:,:3],axis=1).max()),
        D03_full_rate_factors=F['map_factor_count'],D03_adaptive_factors=A['map_factor_count'],D03_full_rate_attempts=F['schedule_audit']['attempted'],D03_adaptive_attempts=A['schedule_audit']['attempted'],
        D03_full_rate_nominal_RMSE=F['groups']['all']['M']['position_m']['rms'],D03_adaptive_nominal_RMSE=A['groups']['all']['M']['position_m']['rms'],
        D03_adaptive_not_promoted=True,D07_source_only_bootstrap_qualified=False,D07_bootstrap_rank_support_failures=R['bootstrap_dispositions'],formal_accuracy=False,promotion=False)
    write(out/'report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
