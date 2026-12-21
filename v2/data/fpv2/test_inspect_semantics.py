import json,math,struct,tempfile,unittest
from pathlib import Path
from inspect_semantics import schemas,decode,Aggregate,validate,ProbeFailure,bag_connections,chunks,record,scan
from test_inspect_source import enc,record as mkrecord,u
HERE=Path(__file__).resolve().parent
class SemanticTests(unittest.TestCase):
    def test_request(self):
        r=json.loads((HERE/'c2b-request.json').read_text());validate(r)
        with self.assertRaises(ProbeFailure):validate(dict(r,reference_kind='independent'))
    def test_wire_header_nested_constants(self):
        d='Header header\nuint8 FIXED=4\nuint8 fix_type\nfloat64 error\n================================================================================\nMSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n'
        defs,const=schemas('test/Fix',d)
        data=struct.pack('<IIII',1,123,45,3)+b'gps'+struct.pack('<Bd',4,.01)
        v=decode('test/Fix',defs,data)
        self.assertEqual(v['header']['stamp'],123000000045);self.assertEqual(v['fix_type'],4);self.assertEqual(const['test/Fix']['uint8 FIXED'],'4')
        with self.assertRaises(ProbeFailure):decode('test/Fix',defs,data+b'x')
    def test_cloud_time_offsets(self):
        a=Aggregate()
        v=dict(header=dict(stamp=100,frame_id='os'),width=4,height=1,point_step=4,row_step=16,is_bigendian=False,fields=[dict(name='t',datatype=6,offset=0,count=1)],data=memoryview(struct.pack('<IIII',0,10,20,30)))
        a.add('/os_cloud_node/points',140,v)
        r=a.result();self.assertEqual(r['sampled_point_time_fields']['t']['max_value'],30);self.assertEqual(r['record_minus_header_ns']['max'],40)
    def test_static_consistency(self):
        a=Aggregate();t=dict(header=dict(frame_id='base'),child_frame_id='imu',transform=dict(translation=dict(x=1.,y=0.,z=0.),rotation=dict(x=0.,y=0.,z=0.,w=1.)))
        a.add('/tf_static',100,dict(transforms=[t,t]))
        e=a.result()['static_tf_edges']['base -> imu'];self.assertEqual(e['count'],2);self.assertEqual(e['max_translation_change'],0)
    def test_synthetic_chunk_scan(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'a.bag'
            def conn(topic,typ,md5,definition,cid):
                return mkrecord({'op':b'\x07','conn':u(cid),'topic':topic.encode()},enc({'type':typ.encode(),'md5sum':md5.encode(),'message_definition':definition.encode()}))
            c=conn('/test','x/Msg','md5','uint32 value',1)
            msg=mkrecord({'op':b'\x02','conn':u(1),'time':struct.pack('<II',12,30)},u(42))
            chunk=mkrecord({'op':b'\x05','compression':b'none','size':u(len(c+msg))},c+msg)
            p.write_bytes(b'#ROSBAG V2.0\n'+chunk+c)
            self.assertEqual(bag_connections(p)[1][0],'/test')
            f,end,mode=next(chunks(p));h,n=record(f,end);self.assertEqual(h[b'op'],b'\x07');f.seek(n,1);h,n=record(f,end);self.assertEqual(h[b'op'],b'\x02');self.assertEqual(f.read(n),u(42))
if __name__=='__main__':unittest.main()
