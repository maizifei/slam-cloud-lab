import unittest
import numpy as np
import coordinate_discovery as d
import reference_audit as a
class CoordinateTests(unittest.TestCase):
    def test_enu(self):
        origin=np.array([0.,0.,5.]);v=d.llh_ecef(np.array([origin,[0.,0.00001,5.],[0.,0.,6.]]))
        e=d.enu(v,origin)
        self.assertLess(np.linalg.norm(e[0]),1e-8);self.assertAlmostEqual(e[1,0],1.1132,places=3);self.assertAlmostEqual(e[2,2],1.,places=5)
    def test_select_physical_coordinate_with_gnss(self):
        t=np.arange(0,160000000000,1000000000,dtype=np.int64)
        llh=np.column_stack([np.linspace(31,31.001,160),np.linspace(103,103.001,160),np.full(160,50.)])
        req=a.read(d.REQ)
        for raw,expected in [(llh,'x_lat_y_lon_z_alt'),(llh[:,[1,0,2]],'x_lon_y_lat_z_alt'),(d.llh_ecef(llh),'xyz_ecef_m')]:
            q,v=d.coordinate_audit((t,raw),{'left':(t,llh),'right':(t,llh)},req)
            self.assertEqual(q['unique_physical_candidate'],expected);self.assertFalse(q['qualified_coordinate_contract'])
            self.assertLess(np.max(abs(v-d.llh_ecef(llh))),1e-6)
        q,v=d.coordinate_audit((t,llh+np.array([1.,0.,0.])),{'left':(t,llh),'right':(t,llh)},req)
        self.assertIsNone(v)
    def test_ambiguous_rejected(self):
        t=np.arange(160,dtype=np.int64)*10**9
        llh=np.column_stack([np.full(160,10.),np.full(160,10.),np.zeros(160)])
        q,v=d.coordinate_audit((t,llh),{'left':(t,llh),'right':(t,llh)},a.read(d.REQ))
        self.assertIsNone(v)
    def test_inventory_lock(self):
        l=a.read(d.REQ)['transition_locks'][0]
        inv=dict(logical_root='FusionPortableV2_dataset_release',listings=[dict(items=[dict(l,directory=False)])])
        d.known_lock(inv,l)
        with self.assertRaises(ValueError):d.known_lock(inv,dict(l,bytes=l['bytes']+1))
