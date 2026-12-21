import unittest
import pathlib
import numpy as np
import reference_audit as a
class AuditTest(unittest.TestCase):
    def test_records(self):
        f=[(100,{}),(200,{}),(300,{})];i=[(101,{}),(202,{}),(350,{})]
        p,q=a.strict_record_pairs(f,i,10);self.assertEqual(p,[(0,0),(1,1)])
        self.assertEqual(q['matched'],2)
        p,q=a.strict_record_pairs([(100,{}),(120,{})],[(110,{}),(130,{})],10)
        self.assertEqual(p,[])
        self.assertEqual(a.strict_record_pairs([(100,{}),(100,{})],i,10)[0],[])
    def test_reference_fit_heldout(self):
        t=np.arange(0,50_000_000_000,100_000_000,dtype=np.int64);s=t/1e9
        x=np.column_stack([s,np.sin(s/2)*5,s*.01])
        R=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        y=x@R+np.array([4,8,2]);z=x.copy();z[s>=20,0]+=3
        r=a.read(pathlib.Path(a.__file__).with_name('c3c-request.json'))
        d=a.compare((t,y),{'clean':(t,x),'drift':(t,z)},r)['tracks']
        self.assertLess(d['clean']['held_out_position_residual_m']['rmse'],1e-10)
        self.assertAlmostEqual(d['drift']['held_out_position_residual_m']['rmse'],3.)
        self.assertFalse(a.compare((t,y),{'line':(t,np.column_stack([s,s*0,s*0]))},r)['tracks']['line']['available'])
    def test_exact_ns(self):
        self.assertEqual(a.exact_ns('1686285959.997352838'),1686285959997352838)
    def test_interpolation(self):
        t=np.array([0,100,1000]);p=np.zeros((3,3));_,mask=a.interpolate(t,p,np.array([50,200,1100]),200)
        self.assertEqual(mask.tolist(),[True,False,False])
if __name__=='__main__':unittest.main()
