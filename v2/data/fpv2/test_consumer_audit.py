import unittest
import numpy as np
from types import SimpleNamespace as M
from consumer_audit import frame,coverage,calibration,FIELDS
class Tests(unittest.TestCase):
    def test_nonmonotonic_organized_cloud(self):
        # Repeat known non-monotonic times; all points pass the fixed range mask.
        a=np.zeros(1024*128,dtype=np.dtype(dict(names=['x','y','z','t'],formats=['<f4','<f4','<f4','<u4'],offsets=[0,4,8,20],itemsize=48)))
        a['x']=4.;a['t'][::2]=90000000;a['t'][1::2]=1000000
        m=M(width=1024,height=128,point_step=48,row_step=49152,is_bigendian=False,data=a.tobytes(),fields=[M(name=k,offset=v[0],datatype=v[1],count=1) for k,v in FIELDS.items()])
        x=frame(m,dict(filter_rate=1,blind_m=2,max_range_m=150))
        self.assertEqual(x['max'],90000000);self.assertEqual(x['last'],1000000);self.assertEqual(x['later_than_last'],65536);self.assertGreater(x['backwards'],0)
        m.fields[-1].datatype=7
        with self.assertRaises(ValueError):frame(m,dict(filter_rate=1,blind_m=2,max_range_m=150))
    def test_bracket(self):
        x=coverage([10,20,30],[10,15,0],[20,29,9]);self.assertEqual(x['bracketed_frames'],2);self.assertEqual(x['unbracketed_frames'],1)
    def test_transform(self):
        t=[.006253,-.011775,.007645]
        c=dict(ouster_static_tf=dict(parent='ouster00',child='ouster00_imu',quaternion_xyzw=[0,0,0,1],translation_m=t),official_sensor_calibration={'ouster00.yaml':dict(translation_sensor_ouster00_imu={'data':t},quaternion_sensor_ouster00_imu={'data':[1,0,0,0]},timeshift_sensor_ouster00_imu=0.)})
        self.assertEqual(calibration(c)['consumer_T_I_L_translation_m'],[-x for x in t])
if __name__=='__main__':unittest.main()
