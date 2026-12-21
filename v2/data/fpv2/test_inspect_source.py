import json,pathlib,struct,tempfile,unittest
from inspect_source import members,ros1,reference,validate,ProbeFailure,config_summary
HERE=pathlib.Path(__file__).resolve().parent
def enc(d):
    a=b''
    for k,v in d.items():
        item=k.encode()+b'='+v;a+=struct.pack('<I',len(item))+item
    return a
def record(h,b):
    a=enc(h);return struct.pack('<I',len(a))+a+struct.pack('<I',len(b))+b
def u(x):return struct.pack('<I',x)
class InspectTests(unittest.TestCase):
    def test_locks(self):
        r=json.loads((HERE/'c2a-request.json').read_text());validate(r)
        with self.assertRaises(ProbeFailure):validate(dict(r,max_extract_bytes=11*1024**3))
        with self.assertRaises(ProbeFailure):validate(dict(r,files=r['files'][:2]))
    def test_archive(self):
        row='Path = seq/raw.bag\nSize = 123\nAttributes = A_ -rw-r--r--\n'
        self.assertEqual(members(row)[0]['bytes'],123)
        for bad in [row.replace('seq/raw','../raw'),row.replace('seq/raw','C:/raw'),row.replace('-rw-r--r--','lrwxrwxrwx'),row+'\n'+row]:
            with self.assertRaises(ProbeFailure):members(bad)
    def test_ros1_index(self):
        with tempfile.TemporaryDirectory() as td:
            p=pathlib.Path(td)/'a.bag'
            p.write_bytes(b'#ROSBAG V2.0\n'+record({'op':b'\x05'},b'chunk')+record({'op':b'\x04','conn':u(7),'count':u(3)},struct.pack('<IIIIIIIII',10,0,0,10,50000000,10,10,100000000,20))+record({'op':b'\x07','conn':u(7),'topic':b'/imu'},enc({'type':b'sensor_msgs/Imu','md5sum':b'abc'})))
            t=ros1(p)[0];self.assertEqual(t['count'],3);self.assertEqual(t['mean_hz'],20);self.assertEqual(t['max_record_gap_ns'],50000000)
            p.write_bytes(p.read_bytes()[:-1])
            with self.assertRaises(ProbeFailure):ros1(p)
    def test_reference_and_config(self):
        with tempfile.TemporaryDirectory() as td:
            p=pathlib.Path(td)/'ref';p.write_text('# title\n1 0 0 0 0 0 0 1\n2 0 0 0 0 0 0 1\n')
            self.assertEqual(reference(p)['numeric_rows'],2);self.assertEqual(reference(p)['first_column_semantics'],'unknown')
            p.write_text('ugv_parking02:\n  calibration: 20230426_calib\n')
            self.assertEqual(config_summary(p)['sequence_calibration_name_hints'],['20230426_calib'])
if __name__=='__main__':unittest.main()
