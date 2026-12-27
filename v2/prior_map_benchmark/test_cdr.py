"""Check CDR offsets, timestamp truncation, short-interval interpolation and gap rejection."""
import struct
from controlled import head,lidar,Ref,np
def check():
    for frame in (b'livox_frame\x00',b'laser\x00',b'x\x00'):
        p=struct.pack('<iII',12,345,len(frame))+frame
        p+=bytes((-len(p))%8)
        points=struct.pack('<IfffBBBx',0,1.,2.,3.,9,10,11)+struct.pack('<IfffBBB',49990000,2.,3.,4.,5,6,7)
        b=struct.pack('<I',256)+p+struct.pack('<QIII',12000000345,2,0,2)+points
        t,tb,x,dt,span=lidar(b)
        assert t==tb==12000000345 and span==49990000
        assert (x==[[1,2,3],[2,3,4]]).all() and dt.tolist()==[0,49990000]
    ref=Ref([(0,[0,0,0,0,0,0,1]),(10,[1,0,0,0,0,0,-1]),(100,[1,0,0,0,0,0,1])],30)
    assert ref.continuous(0,10) and not ref.continuous(5,80) and not ref.continuous(11,12)
    q,y=ref.at(np.array([5]))
    assert y[0,0]==.5 and q.magnitude()[0]==0
    print('PASS binary layout, quaternion signs and gap exclusions')
if __name__=='__main__':check()
