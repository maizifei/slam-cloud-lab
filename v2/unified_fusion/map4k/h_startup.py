"""R1 causal fixed source-clock warmup, not a rejection-epoch blacklist.
The prior full tape is rebuilt exactly, then only the LIO prefix is omitted.
All IMU, retained LIO CDR/delivery, graph gates and frozen binaries unchanged.
"""
import sys,shutil
from pathlib import Path
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4j'))
import d07_h as j
h,p=j.h,j.p
IMU,LIO=j.IMU,j.LIO
WARMUP_NS=2_000_000_000
def prepare(native,template,previous,out):
    import rosbag2_py as rb
    j.prepare(native,template,out)
    q=h.read(out/'input.json');prev=h.read(previous/'arm/input.json');assert q==prev
    assert h.sha(out/'core.yaml')==h.sha(previous/'arm/core.yaml')
    z=h.read(out/'source-plan.json');old=list(p.rows(out/'bag'));assert p.fingerprint(old)==q
    cut=z['raw_imu_first_ns']+WARMUP_NS
    omitted=[p.epoch(b) for n,d,b in old if n==LIO and p.epoch(b)<cut]
    data=[r for r in old if r[0]==IMU or p.epoch(r[2])>=cut]
    assert len(omitted)>0 and len(data)+len(omitted)==len(old)
    assert [r for r in data if r[0]==IMU]==[r for r in old if r[0]==IMU]
    h.write(out/'all-source-input.json',q);h.write(out/'startup-policy.json',dict(
        method='fixed first 2 seconds of source IMU time; no per-rejection timestamp list used',
        first_imu_ns=z['raw_imu_first_ns'],warmup_ns=WARMUP_NS,cut_ns=cut,excluded_LIO_epochs=omitted,
        full_input_equals_Map4J=True,all_IMU_CDR_and_delivery_exact=True,retained_LIO_CDR_and_delivery_exact=True,promotion=False))
    shutil.rmtree(out/'bag')
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,t in [(IMU,'sensor_msgs/msg/Imu'),(LIO,'nav_msgs/msg/Odometry')]:w.create_topic(rb.TopicMetadata(id=0,name=n,type=t,serialization_format='cdr'))
    for n,d,b in data:w.write(n,b,d)
    del w
    assert list(p.rows(out/'bag'))==data
    Q=p.fingerprint(data);assert Q[IMU]==q[IMU]
    ro=h.read(out/'lio-roster.json');h.write(out/'all-lio-roster.json',ro)
    selected=[x for x in ro if x['stamp_ns']>=cut];assert Q[LIO]['header_ns']==[x['stamp_ns'] for x in selected]
    h.write(out/'lio-roster.json',selected);h.write(out/'input.json',Q)
    z.update(startup_policy='fixed causal 2 s IMU epoch prefix',startup_excluded_LIO=len(omitted),selected_lio_count=len(selected))
    h.write(out/'source-plan.json',z)
def audit(out):
    from h_audit import audit as accounting
    accounting(out,out,strict=True)
    j.audit(out)
    r=h.read(out/'H0-report.json');r.update(stage='Map-4K-D07-H-R1',startup_policy=h.read(out/'startup-policy.json'));h.write(out/'H0-report.json',r)
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'prepare':prepare,'replay':j.replay,'audit':audit}[mode](*map(Path,a))
