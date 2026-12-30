"""Instrument the pinned partner LIO-only driver; no source/algorithm changes.
Native world points are retained at a fixed one-per-source-second cadence.
All callback headers/counts are recorded; no reference, prior map, seed or GNSS.
"""
import hashlib,json,sys,time
from pathlib import Path
import numpy as np

def sha_bytes(b):return hashlib.sha256(b).hexdigest()
class WorldCapture:
    def __init__(self,out):
        self.out=out;self.dir=out/'world_scans';self.dir.mkdir()
        self.logs=[];self.bins=set();self.origin=None
    def capture(self,msg):
        receive=time.monotonic_ns()
        t=int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
        if self.origin is None:self.origin=t
        b=(t-self.origin)//10**9
        row=dict(stamp_ns=t,recv_mono_ns=receive,frame=msg.header.frame_id,
            points=int(msg.width)*int(msg.height),width=int(msg.width),height=int(msg.height),
            point_step=int(msg.point_step),row_step=int(msg.row_step),bin=int(b),
            fields=[[f.name,int(f.offset),int(f.datatype),int(f.count)] for f in msg.fields],
            selected=False)
        self.logs.append(row)
        assert row['frame']=='world' and t>0 and msg.height==1 and row['points']>0
        assert not msg.is_bigendian and msg.row_step==len(msg.data)==msg.width*msg.point_step
        fields={f.name:f for f in msg.fields}
        assert all(fields[k].datatype==7 and fields[k].count==1 and fields[k].offset+4<=msg.point_step for k in 'xyz')
        if b in self.bins or b<0:return
        self.bins.add(b)
        raw=bytes(msg.data)
        xyz=np.column_stack([np.ndarray((msg.width,),dtype='<f4',buffer=raw,offset=fields[k].offset,strides=(msg.point_step,)) for k in 'xyz']).astype('<f4')
        assert np.isfinite(xyz).all()
        p=self.dir/(str(len(self.logs)-1)+'.xyz')
        data=xyz.tobytes();p.write_bytes(data)
        row.update(selected=True,file=p.name,xyz_sha256=sha_bytes(data),native_data_sha256=sha_bytes(raw))
    def save(self):
        (self.out/'world-callbacks.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in self.logs))
        (self.out/'world-capture.json').write_text(json.dumps(dict(source_time_origin_ns=self.origin,all_callbacks=len(self.logs),
            retained=len(self.bins),period_ns=10**9,selection='first received cloud in each source-stamp bin; no replacement',
            point_format='little-endian float32 XYZ in native world frame',map_access=False,seed_access=False,reference_access=False,gnss=False),indent=2)+'\n')
def patch(src):
    edits=[
        ('from sensor_msgs.msg import Imu','from sensor_msgs.msg import Imu, PointCloud2'),
        ("'lio.output.map':False,'lio.output.dense':False","'lio.output.map':True,'lio.output.dense':True,'lio.output.pub_step':1"),
        ('rows=[];imu_rows=[];sent=[];resources=[]','rows=[];imu_rows=[];sent=[];resources=[];world_capture=WorldCapture(out)'),
        ("node.create_subscription(Odometry,'/lio/imu/odom',lambda msg:capture(msg,imu_rows),2000)",
         "node.create_subscription(Odometry,'/lio/imu/odom',lambda msg:capture(msg,imu_rows),2000)\n    node.create_subscription(PointCloud2,'/lio/cloud_world',world_capture.capture,100)"),
        ('save();node.destroy_node();rclpy.shutdown()','world_capture.save();save();node.destroy_node();rclpy.shutdown()')
    ]
    for old,new in edits:
        assert src.count(old)==1,old
        src=src.replace(old,new)
    return src
def main(partner,ds,runtime,install,out):
    driver=partner/'v2/prior_map_benchmark/e06_b1_r1_s3.py'
    sys.path.insert(0,str(driver.parent));src=driver.read_text()
    changed=patch(src)
    out.mkdir(parents=True,exist_ok=True)
    (out/'driver-receipt.json').write_text(json.dumps(dict(source_sha256=sha_bytes(src.encode()),instrumented_sha256=sha_bytes(changed.encode()),
        partner_commit='45544ff46777d89a5df53c719680669c9985e8cf',native_changes='output map/dense on, pub_step=1; only subscribe and archive; map saving remains off'),indent=2))
    scope={'__name__':'map4_capture_driver','__file__':str(driver),'WorldCapture':WorldCapture}
    exec(compile(changed,str(driver),'exec'),scope)
    scope['main'](ds,runtime,install,out)
if __name__=='__main__':
    main(Path(sys.argv[1]).resolve(),sys.argv[2],*map(lambda x:Path(x).resolve(),sys.argv[3:]))
