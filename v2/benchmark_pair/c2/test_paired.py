import unittest,numpy as np
from scipy.spatial.transform import Rotation
from paired import fit_yaw,interpolate,antenna
class Tests(unittest.TestCase):
    def test_startup_transform(self):
        x=np.column_stack((np.linspace(0,10,30),np.linspace(0,3,30)**2,np.zeros(30)))
        R=Rotation.from_euler('z',35,degrees=True).as_matrix()
        y=x@R.T+[1,2,3]
        r,t,q=fit_yaw(x,y)
        self.assertTrue(np.allclose(x@r+t,y))
        self.assertAlmostEqual(q['yaw_deg'],35)
    def test_no_extrapolation_gap_and_lever(self):
        a=np.array([[0,0,0,0,0,0,0,1],[.1,1,0,0,0,0,0,1],[1,2,0,0,0,0,0,1]],float)
        self.assertEqual(interpolate(a,[-.1,0,.05,.5,1,1.1],.15).tolist(),[False,True,True,False,True,False])
        self.assertTrue(np.allclose(antenna(a,[.05],[0,1,0]),[[.5,1,0]]))
if __name__=='__main__':unittest.main()
