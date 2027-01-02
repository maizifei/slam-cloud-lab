"""New FPV2 full source native LIO; historical pinned Super-LIO Ouster max_end.
No reference or GNSS enters the frontend. Explicit ROS1 field mapping and CDR readback avoids
a second full-size cloud bag; actual callback receipts determine admission.
"""
import collections,hashlib,json,math,os,signal,sqlite3,subprocess,sys,time
from pathlib import Path
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores,get_typestore
import source_qual as S
import bridge
from rosbags.typesys import get_types_from_msg
import rclpy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.serialization import serialize_message,deserialize_message
from sensor_msgs.msg import Imu,PointCloud2,NavSatFix
from nav_msgs.msg import Odometry
H=Path(__file__).resolve().parent
LID='/os_cloud_node/points';IMU='/os_cloud_node/imu/data_raw'
def stamp(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def replay(bag,out,q):
    assert q['archive_receipt']==prior['archive_receipt'] and q['bag_receipt']==prior['bag_receipt']
    q['prior_source_exact']=True;q['stage']='native_lio_startup';S.R.write(out/'report.json',q)
    expected=S.R.read(qualified/'sensor-header-roster.json')
    expected_fix=S.R.read(qualified/'gnss-rows.json')
    cfg=out/'super_lio.yaml';cfg.write_bytes((H/'fpv2_max_end.yaml').read_bytes())
    q['parameter_sha256']=S.R.sha(cfg);q['max_end_hypothesis_only']=True
    q['groundtruth_or_GNSS_published_to_frontend']=False
    scans=out/'scans';scans.mkdir();trace=out/'delivery';trace.mkdir()
    native=out/'measurements.sqlite3';db=sqlite3.connect(native)
    db.execute('CREATE TABLE measurements(id INTEGER PRIMARY KEY,topic TEXT,record_ns INTEGER,header_ns INTEGER,callback_mono_ns INTEGER,cdr BLOB)')
    pubtimes={LID:[],IMU:[]};gnssseen=collections.Counter();rows=[];loc=[];last=None;count=collections.Counter()
    store=get_typestore(Stores.ROS1_NOETIC)
    custom_store=get_typestore(Stores.ROS1_NOETIC)
    custom_topics={'/3dm_ins/nav/heading','/3dm_ins/nav/dual_antenna_status','/3dm_ins/nav/status','/3dm_ins/nav/aiding_summary','/3dm_ins/gnss_left/fix_info','/3dm_ins/gnss_right/fix_info','/3dm_ins/gnss_left/aiding_status','/3dm_ins/gnss_right/aiding_status'}
    db.execute('CREATE TABLE native_status(id INTEGER PRIMARY KEY,topic TEXT,record_ns INTEGER,header_ns INTEGER,msgtype TEXT,raw BLOB)')
    custom_count=collections.Counter();custom_schema={};custom_first={};custom_fields={};custom_errors={};semantic_count=collections.Counter()
    def extract_scalar(m):
        out={}
        for k in getattr(m,'__dataclass_fields__',{}):
            if k in ('header','__msgtype__'):continue
            x=getattr(m,k)
            if isinstance(x,(bool,int,float,str,np.integer,np.floating)):
                if isinstance(x,(float,np.floating)) and not np.isfinite(x):x=None
                elif isinstance(x,np.generic):x=x.item()
                out[k]=x
        return out
    rclpy.init();node=rclpy.create_node('map5af_native_source')
    def qos(n,rel=ReliabilityPolicy.RELIABLE):return QoSProfile(depth=n,reliability=rel,durability=DurabilityPolicy.VOLATILE)
    pubs={LID:node.create_publisher(PointCloud2,LID,qos(20)),IMU:node.create_publisher(Imu,IMU,qos(500))}
    def add(topic,record,h,raw):db.execute('INSERT INTO measurements(topic,record_ns,header_ns,callback_mono_ns,cdr) VALUES(?,?,?,?,?)',(topic,record,h,time.monotonic_ns(),bytes(raw)))
    def cb(m):
        p=m.pose.pose.position;r=m.pose.pose.orientation;h=stamp(m)
        loc.append((h,p.x,p.y,p.z,r.x,r.y,r.z,r.w,m.header.frame_id,m.child_frame_id));add('/lio/odom',last,h,serialize_message(m))
    sub=node.create_subscription(Odometry,'/lio/odom',cb,qos(500,ReliabilityPolicy.BEST_EFFORT))
    env=dict(os.environ,FPV2_DELIVERY_DIR=str(trace.resolve()))
    with (out/'lio.log').open('w') as log:
        proc=subprocess.Popen([str(binary), '--ros-args','--params-file',str(cfg.resolve())],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            deadline=time.monotonic()+45;stable=None;graph={}
            while time.monotonic()<deadline:
                assert proc.poll() is None
                rclpy.spin_once(node,timeout_sec=.1)
                graph={k:dict(matched=p.get_subscription_count(),subscribers=[dict(name=x.node_name,reliability=x.qos_profile.reliability.name) for x in node.get_subscriptions_info_by_topic(k)]) for k,p in pubs.items()}
                ok=all(v['matched']==1 and len(v['subscribers'])==1 and v['subscribers'][0]['reliability']=='RELIABLE' and v['subscribers'][0]['name'] in ('super_lio','_NODE_NAME_UNKNOWN_') for v in graph.values())
                named=ok and all(v['subscribers'][0]['name']=='super_lio' for v in graph.values())
                stable=(stable or time.monotonic()) if ok else None
                if stable and time.monotonic()-stable>=(2 if named else 6):break
            q['startup_graph']=graph;S.R.write(out/'report.json',q)
            assert stable is not None and time.monotonic()-stable>=2
            base=None;beg=None;previous=None
            with Reader(bag) as reader:
                cs=[c for c in reader.connections if c.topic in pubs or c.topic in expected_fix or c.topic in custom_topics]
                assert (set(pubs)|set(expected_fix))<= {c.topic for c in cs}
                for c in cs:
                    if c.topic not in custom_topics:continue
                    definition=c.msgdef.data if hasattr(c.msgdef,'data') else str(c.msgdef)
                    custom_schema[c.topic]=dict(msgtype=c.msgtype,definition=definition,declared_count=c.msgcount)
                    try:
                        types=get_types_from_msg(definition,c.msgtype);custom_store.register({k:v for k,v in types.items() if k not in custom_store.types})
                    except Exception as e:custom_errors[c.topic]=type(e).__name__
                S.R.write(out/'status-schemas.json',custom_schema)
                for c,rec,raw in reader.messages(connections=cs):
                    rec=int(rec);topic=c.topic;assert proc.poll() is None
                    if topic in custom_topics:
                        h=None;fields={}
                        try:
                            msg=custom_store.deserialize_ros1(raw,c.msgtype);h=stamp(msg) if hasattr(msg,'header') else None;fields=extract_scalar(msg)
                            if topic not in custom_first:custom_first[topic]=dict(record_ns=rec,header_ns=h,fields=fields)
                            for k,v in fields.items():
                                if isinstance(v,(int,bool)):
                                    c0=custom_fields.setdefault(topic,{}).setdefault(k,collections.Counter());c0[str(v)]+=1
                        except Exception as e:custom_errors[topic]=type(e).__name__
                        db.execute('INSERT INTO native_status(topic,record_ns,header_ns,msgtype,raw) VALUES(?,?,?,?,?)',(topic,rec,h,c.msgtype,bytes(raw)));custom_count[topic]+=1
                        continue
                    h=S.epoch(raw)
                    assert previous is None or rec>=previous;previous=rec
                    if base is None:base=rec;beg=time.monotonic()
                    if topic in expected_fix:
                        i=gnssseen[topic];r=expected_fix[topic][i]
                        assert r['record_ns']==rec and r['header_ns']==h and r['raw_sha256']==hashlib.sha256(raw).hexdigest()
                        source=store.deserialize_ros1(raw,c.msgtype);m,cdr=bridge.convert(source,c.msgtype);assert stamp(m)==h;semantic_count[topic]+=1
                        add(topic,rec,h,cdr);gnssseen[topic]+=1
                        continue
                    i=count[topic];assert h==expected[topic][i];count[topic]+=1
                    source=store.deserialize_ros1(raw,c.msgtype);target,cdr=bridge.convert(source,c.msgtype);assert stamp(target)==h;semantic_count[topic]+=1
                    if topic==IMU:
                        add(topic,rec,h,cdr)
                    elif i%50==0: # uniform source roster, no matching/truth selection
                        m=source;assert stamp(m)==h and not m.is_bigendian
                        f={a.name:a for a in m.fields};keys=['x','y','z','t'];assert all(f[k].datatype==7 for k in keys[:3]) and f['t'].datatype==6
                        dt=np.dtype(dict(names=keys,formats=['<f4']*3+['<u4'],offsets=[f[k].offset for k in keys],itemsize=m.point_step))
                        v=np.ndarray((m.height,m.width),dtype=dt,buffer=m.data,strides=(m.row_step,m.point_step));xyz=np.column_stack([v[k].reshape(-1) for k in keys[:3]]);ok=np.isfinite(xyz).all(axis=1);ts=v['t'].reshape(-1)[ok].copy()
                        assert len(ts)>0;dst=scans/(f'{i:05d}.npz');np.savez_compressed(dst,xyz=xyz[ok],raw_t_uint32=ts)
                        rows.append(dict(source_index=i,header_ns=h,record_ns=rec,frame_id=m.header.frame_id,points=len(ts),t_min=int(ts.min()),t_max=int(ts.max()),file=dst.name,sha256=S.R.sha(dst),raw_source_sha256=hashlib.sha256(raw).hexdigest()))
                    # Publish verified typed ROS2 message. IMU is unscaled.
                    while time.monotonic()<beg+(rec-base)/1e9:rclpy.spin_once(node,timeout_sec=.001)
                    last=rec;pubs[topic].publish(target);pubtimes[topic].append(h)
                    if topic==LID:
                        assert pubs[topic].wait_for_all_acked(Duration(seconds=5))
                        rclpy.spin_once(node,timeout_sec=0)
                        if count[LID]%200==0:
                            db.commit();q.update(stage='native_lio_replaying',partial_counts=dict(count),partial_lio=len(loc));S.R.write(out/'report.json',q)
                            print('native lidar',count[LID],'lio',len(loc),flush=True)
                    else:rclpy.spin_once(node,timeout_sec=0)
            for p in pubs.values():assert p.wait_for_all_acked(Duration(seconds=5))
            end=time.monotonic()+8
            while time.monotonic()<end and proc.poll() is None:rclpy.spin_once(node,timeout_sec=.05)
            assert proc.poll() is None
        finally:
            q.update(partial_counts=dict(count),partial_lio=len(loc),partial_gnss=dict(gnssseen),semantic_readback_counts=dict(semantic_count),native_status_counts=dict(custom_count));S.R.write(out/'report.json',q)
            db.commit();db.close()
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(15)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            node.destroy_node();rclpy.shutdown()
    delivery={}
    for topic,key in ((LID,'lidar'),(IMU,'imu')):
        observed=[int(a)*10**9+int(b) for a,b in (s.split() for s in (trace/(key+'.stamps')).read_text().splitlines())]
        want=expected[topic];(trace/(key+'-published-ns.txt')).write_text(''.join(str(n)+'\n' for n in pubtimes[topic]))
        delivery[key]=dict(expected=len(want),published=len(pubtimes[topic]),observed=len(observed),exact_ordered=want==pubtimes[topic]==observed)
    S.R.write(out/'delivery.json',delivery)
    S.R.write(out/'native-status-summary.json',dict(counts=dict(custom_count),first_fields=custom_first,integer_field_counts=custom_fields,decoder_errors=custom_errors,heading_semantics_unverified=True,raw_status_preserved=True))
    assert all(custom_count[k]==v['declared_count'] for k,v in custom_schema.items())
    assert all(semantic_count[k]==len(v) for k,v in expected_fix.items()) and all(semantic_count[k]==len(expected[k]) for k in pubs)
    assert all(gnssseen[k]==len(v) for k,v in expected_fix.items())
    t=np.array([r[0] for r in loc],np.int64);p=np.array([r[1:8] for r in loc]);assert len(t)>1
    assert np.isfinite(p).all() and np.all(np.diff(t)>0) and np.max(abs(np.linalg.norm(p[:,3:],axis=1)-1))<.002
    with (out/'lio-ns.txt').open('w') as f:
        for r in loc:f.write(str(r[0])+' '+' '.join(format(x,'.17g') for x in r[1:8])+'\n')
    S.R.write(out/'scan-roster.json',rows)
    duration=(expected[LID][-1]-expected[LID][0])/1e9
    q.update(delivery_receipt=delivery,lio_samples=len(t),lio_span_s=float((t[-1]-t[0])/1e9),max_lio_gap_s=float(max(np.diff(t))/1e9),max_lio_step_m=float(np.max(np.linalg.norm(np.diff(p[:,:3],axis=0),axis=1))),lio_frames=sorted({(r[8],r[9]) for r in loc}),sampled_scans=len(rows),tape_sha256=S.R.sha(native),lio_sha256=S.R.sha(out/'lio-ns.txt'),raw_GNSS_receipt_exact=True,gnss_summary=prior['gnss_summary'],native_pair=prior['native_pair'])
    q['native_lio_delivery_gate']=bool(all(x['exact_ordered'] for x in delivery.values()) and len(t)>=.95*len(expected[LID]) and q['lio_span_s']>=.95*duration and q['max_lio_gap_s']<=1 and q['max_lio_step_m']<=2)
    S.R.write(out/'report.json',q);assert q['native_lio_delivery_gate']
if __name__=='__main__':
    seq=sys.argv[1];inventory,qualified,out,binary=map(Path,sys.argv[2:]);binary=binary.resolve()
    key=('map5AG' if seq=='ugv_parking00' else 'map5AC')+'-FPV2-'+seq+'-native-qualified';lock=S.R.read(H/'INPUT_LOCK.json')[key];S.R.meta(lock);S.R.tree(lock,qualified)
    prior=S.R.read(qualified/'report.json');assert prior['stage']=='completed' and prior['sequence']==seq
    S.inspect_fp=replay;S.source('FPV2',seq,inventory,out)
