"""Synthetic map subset, strict timestamp/coverage, and source-only preparation tests."""
import csv,sqlite3,struct,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scipy.spatial import cKDTree
import e06_b2e3b_map as geom
import e06_b2e3b_overlap as overlap
from types import SimpleNamespace as NS

def table(p,columns,data):
    with p.open('w') as f:w=csv.writer(f);w.writerow(columns);w.writerows(data)

def payload(t,points):
    frame=b'livox_frame\x00';h=4+((12+len(frame)+7)//8)*8
    head=bytearray(h);head[:4]=b'\x00\x01\x00\x00';struct.pack_into('<iII',head,4,t//10**9,t%10**9,len(frame));head[16:16+len(frame)]=frame
    data=bytearray(head)+struct.pack('<QIII',t,len(points),0,len(points))
    for i,p in enumerate(points):data+=struct.pack('<IfffBBBB',i*1_000_000,*p,1,0,0,0)
    return bytes(data)
class GeometryTest(unittest.TestCase):
    def test_tile_subset(self):
        a=np.array([[0,0,0],[1,1,0],[-17,0,0],[18,0,0],[40,2,0],[64,0,0]],dtype='<f4')
        _,inv,_,core,ranks,m=geom.tile_plan(a,[0,0])
        self.assertTrue(m['CORE_ONLY'][inv][0]);self.assertFalse(m['CORE_ONLY'][inv][-1])
        for x,y in zip(geom.PROFILES,geom.PROFILES[1:]):self.assertTrue(np.all(~m[y]|m[x]))
        self.assertEqual(geom.tile_rank(-3,4),geom.tile_rank(-3,4))
    def test_interpolation_no_extrapolation(self):
        t=np.array([1_000_000_000,1_100_000_000,1_600_000_000],dtype=np.int64)
        p=np.array([[0,0,0,0,0,0,1],[1,0,0,0,0,0,1],[2,0,0,0,0,0,1]])
        ref=overlap.Ref(t,p);xyz=np.zeros((4,3));dt=np.array([0,50_000_000,300_000_000,700_000_000])
        pr,valid=ref.apply_interpolated(t[0],xyz,dt)
        self.assertEqual(valid.tolist(),[True,True,False,False]);np.testing.assert_allclose(pr[:,0],[0,.5])
        x=ref.apply_rigid(t[1],xyz);np.testing.assert_allclose(x[:,0],1)
    def test_pc2(self):
        a=np.zeros(2,dtype=np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('t','<u4')]))
        a['x']=[1,2];a['t']=[0,5]
        m=NS(header=NS(stamp=NS(sec=1,nanosec=0),frame_id='livox_frame'),height=1,width=2,point_step=16,row_step=32,is_bigendian=False,data=a.tobytes(),
             fields=[NS(name=x,offset=i*4,datatype=6 if x=='t' else 7,count=1) for i,x in enumerate(['x','y','z','t'])])
        xyz,dt=overlap.pc2(m,10**9);np.testing.assert_array_equal(xyz[:,0],[1,2]);np.testing.assert_array_equal(dt,[0,5])
    def test_end_to_end(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);rt=root/'runtime';rt.mkdir();ev=root/'eval';ev.mkdir();v=root/'variants';out=root/'audit'
            a=np.array([[1,0,0],[18,0,0],[40,0,0]],dtype='<f4');geom.write_pcd(rt/'map.pcd',a)
            t=[1_000_000_000+i*100_000_000 for i in range(4)]
            geom.write(rt/'seed.json',dict(dataset='D03',frame='map',base_frame='livox_frame',stamp_ns=t[0],bag_ns=t[0],pose_xyzw=[0,0,0,0,0,0,1]))
            with sqlite3.connect(rt/'tape.sqlite') as db:
                db.execute('CREATE TABLE packets (seq INT,topic TEXT,stamp_ns INT,bag_ns INT,data BLOB)')
                db.executemany('INSERT INTO packets VALUES (?,?,?,?,?)',[(i,'/livox/lidar',u,u,payload(u,a)) for i,u in enumerate(t)])
            table(ev/'reference.csv',['stamp_ns','x','y','z','qx','qy','qz','qw'],[[u,0,0,0,0,0,0,1] for u in t]);table(ev/'clouds.csv',['stamp_ns','bag_ns'],[[u,u] for u in t])
            m=dict(dataset='D03',map_sha256=geom.sha(rt/'map.pcd'),seed_sha256=geom.sha(rt/'seed.json'),tape_sha256=geom.sha(rt/'tape.sqlite'),reference_sha256=geom.sha(ev/'reference.csv'),
                clouds_sha256=geom.sha(ev/'clouds.csv'),reference_rows=len(t),s1_cloud_topic='/livox/lidar',counts={'/livox/lidar':len(t)},reference_pose_frame_hypothesis='T_map_lidar, no alignment')
            geom.write(rt/'manifest.json',m);geom.write(ev/'manifest.json',m)
            with patch.dict(geom.MANIFEST,D03=geom.sha(rt/'manifest.json')),patch.dict(geom.LOCKS,D03=(m['map_sha256'],len(a))),patch.dict(overlap.EXPECTED,D03=4):
                r=geom.prepare('D03',rt/'map.pcd',rt/'seed.json',rt/'manifest.json',v)
                self.assertEqual(r['profiles']['FULL']['map_sha256'],m['map_sha256'])
                overlap.main('D03',rt,ev,v,out);res=geom.read(out/'result.json')
                x=res['modes']['HEADER_RIGID'];self.assertEqual(x['FULL']['postseed']['thresholds']['050']['point_support'],1.)
                self.assertAlmostEqual(x['CORE_ONLY']['postseed']['thresholds']['050']['point_support'],1/3)
                self.assertEqual(res['postseed_expected'],3)
                y=res['modes']['POINT_TIME_INTERPOLATED']['FULL']['postseed'];self.assertLess(y['evaluated_fraction'],1.)
                self.assertEqual(y['thresholds']['100']['point_support'],1.)
                self.assertTrue(all(x[b]['postseed']['thresholds']['050']['point_support']<=x[a]['postseed']['thresholds']['050']['point_support'] for a,b in zip(geom.PROFILES,geom.PROFILES[1:])))
                # A byte change must fail independent retained-map admission.
                f=v/'GRID25/map.pcd';f.chmod(0o644)
                with f.open('ab') as q:q.write(b'x')
                with self.assertRaises(AssertionError):geom.verify('D03',rt/'map.pcd',rt/'seed.json',rt/'manifest.json',v)
if __name__=='__main__':unittest.main()
