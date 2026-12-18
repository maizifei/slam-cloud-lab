import math,struct,tempfile
from pathlib import Path
from types import SimpleNamespace as N
import numpy as np
from extract import cloud_audit,geometry,compare_imu,f
def cloud(big,with_time):
    fields=[N(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z')+('time',) if with_time else ('x','y','z'))]
    step=16 if with_time else 12;w=60;h=2;row=w*step+8;data=bytearray(row*h)
    for a in range(h):
        for j in range(w):
            v=(1.,2.,3.,(a*w+j)*.0008) if with_time else (1.,2.,3.)
            struct.pack_into(('>' if big else '<')+'f'*len(v),data,a*row+j*step,*v)
    return N(width=w,height=h,point_step=step,row_step=row,data=np.frombuffer(data,dtype=np.uint8),is_bigendian=big,fields=fields,
             header=N(stamp=N(sec=100,nanosec=0),frame_id='lidar'))
for big in (False,True):
    q=cloud_audit(cloud(big,True),100000000100)
    assert q['finite_xyz']==120 and q['point_time']['time']['valid']==120
    assert abs(q['point_time']['time']['span_raw']-.0952)<1e-6
    assert q['point_time']['time']['plausible_duration_hypotheses'][0]['unit_hypothesis']=='s'
q=cloud_audit(cloud(False,False),100000000000);assert q['point_time']=={}
with tempfile.TemporaryDirectory() as d:
    repo=Path(d);p=repo/'racecar_utils/urdf';p.mkdir(parents=True)
    (p/'test.urdf').write_text('<robot><link name="base"/><link name="imu"/><link name="lidar"/><joint name="a" type="fixed"><parent link="base"/><child link="imu"/><origin xyz="1 0 0"/></joint><joint name="b" type="fixed"><parent link="base"/><child link="lidar"/><origin xyz="2 0 0"/></joint></robot>')
    g=geometry(repo,'imu','lidar');assert len(g)==1 and g[0]['T_I_L_candidate'][0][3]==1.
anchor=1325618993000;base=f.utc(anchor);header=base+.5;bag=int((base+.51)*1e9)
vals=(1.,2.,3.,4.,5.,6.)
r=dict(zip(('time_s','bag_time_s','ax','ay','az','wx','wy','wz'),(header-base+1.,bag/1e9-base+1.,*vals)))
assert compare_imu([(header,bag,vals)],[r],anchor)==1
print('D-D-A extraction selftest passed: endian, row padding, time-field absence, URDF and exact IMU overlap')
