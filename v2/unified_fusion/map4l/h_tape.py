"""Serialize a single new trace-qualified full native tape once, fork raw CDR.
Never assert byte equivalence with J/K's reconstructed old ROS bag.
"""
import json,shutil,sys,hashlib
from pathlib import Path
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4j'))
import d07_h as j
h,p=j.h,j.p;IMU,LIO=j.IMU,j.LIO
WARMUP=2_000_000_000
def writebag(data,path,types):
    import rosbag2_py as rb
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(path),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,t in types.items():w.create_topic(rb.TopicMetadata(id=0,name=n,type=t,serialization_format='cdr'))
    for n,t,b in data:w.write(n,b,t)
    del w
    assert list(p.rows(path))==data
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def manifest(root):
    return {x.relative_to(root).as_posix():sha(x) for x in sorted(root.rglob('*')) if x.is_file() and x.name!='shared-tape.json'}
def prepare(native,template,out):
    out.mkdir(parents=True);j.prepare(native,template,out/'full')
    a=out/'full';b=out/'warmup';full=list(p.rows(a/'bag'));Q=p.fingerprint(full);assert Q==h.read(a/'input.json')
    z=h.read(a/'source-plan.json');cut=z['raw_imu_first_ns']+WARMUP
    raw=[x for x in full if x[0]==IMU or p.epoch(x[2])>=cut];omitted=[p.epoch(x[2]) for x in full if x[0]==LIO and p.epoch(x[2])<cut]
    assert omitted and [x for x in raw if x[0]==IMU]==[x for x in full if x[0]==IMU]
    shutil.copytree(a,b,ignore=shutil.ignore_patterns('bag'));writebag(raw,b/'bag',{IMU:'sensor_msgs/msg/Imu',LIO:'nav_msgs/msg/Odometry'})
    R=p.fingerprint(raw);assert R[IMU]==Q[IMU]
    ro=h.read(a/'lio-roster.json');keep=[v for v in ro if v['stamp_ns']>=cut];assert R[LIO]['header_ns']==[v['stamp_ns'] for v in keep]
    h.write(b/'input.json',R);h.write(b/'lio-roster.json',keep)
    z.update(startup_policy='fixed causal 2 s source IMU prefix',startup_excluded_LIO=len(omitted),selected_lio_count=len(keep));h.write(b/'source-plan.json',z)
    h.write(a/'startup-policy.json',dict(mode='full',excluded_LIO_epochs=[],promotion=False))
    h.write(b/'startup-policy.json',dict(mode='warmup',cut_ns=cut,warmup_ns=WARMUP,excluded_LIO_epochs=omitted,promotion=False))
    m=dict(stage='Map-4L-D07-shared',dataset='D07',native_H_input_manifest_sha256=sha(native/'H_INPUT_SHA256SUMS'),native_callback_receipt_sha256=sha(native/'lio-odom.jsonl'),
      all_CDR_serialized_once=True,retained_LIO_and_IMU_CDR_delivery_exact=True,full=p.compact(Q),warmup=p.compact(R),cut_ns=cut,excluded_LIO_epochs=omitted,
      no_reference=True,gnss=False,map=False,files=manifest(out),formal_accuracy=False,promotion=False)
    h.write(out/'shared-tape.json',m);print(json.dumps({k:v for k,v in m.items() if k!='files'},indent=2));verify(out)
def verify(out):
    m=h.read(out/'shared-tape.json');assert m['files']==manifest(out)
    a=list(p.rows(out/'full/bag'));b=list(p.rows(out/'warmup/bag'))
    Q=p.fingerprint(a);R=p.fingerprint(b)
    assert Q==h.read(out/'full/input.json') and R==h.read(out/'warmup/input.json') and p.compact(Q)==m['full'] and p.compact(R)==m['warmup']
    assert b==[x for x in a if x[0]==IMU or p.epoch(x[2])>=m['cut_ns']]
    assert [p.epoch(x[2]) for x in a if x[0]==LIO and p.epoch(x[2])<m['cut_ns']]==m['excluded_LIO_epochs']
    return m
def select(root,arm,out):
    assert arm in ('full','warmup');m=verify(root);shutil.copytree(root/arm,out);shutil.copyfile(root/'shared-tape.json',out/'shared-tape.json')
    assert p.compact(p.fingerprint(p.rows(out/'bag')))==m[arm]
def audit(out,arm):
    sys.path.insert(0,str(U/'map4k'));from h_audit import audit
    r=audit(out,out,strict=arm=='warmup')
    if arm=='warmup':j.audit(out)
    r.update(stage='Map-4L-D07-H',arm=arm,strict_association_gate_pass=r['original_strict_gate_pass'],shared_tape_sha256=sha(out/'shared-tape.json'))
    h.write(out/'H-report.json',r)
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='prepare':prepare(*map(Path,a))
    elif mode=='select':select(Path(a[0]),a[1],Path(a[2]))
    elif mode=='replay':j.replay(Path(a[0]))
    elif mode=='audit':audit(Path(a[0]),a[1])
    else:verify(Path(a[0]))
