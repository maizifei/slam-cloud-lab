"""Dependency-light numerical checks without ROS or dataset."""
import ast,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
def extract():
    src=ast.parse(Path(__file__).with_name('live.py').read_text());keep=[n for n in src.body if isinstance(n,ast.FunctionDef) and n.name in ('interp','hf_seed')]
    ns=dict(np=np,Rotation=Rotation,Slerp=Slerp,BASE=np.array([-.073,-.023,-.172]));exec(compile(ast.Module(body=keep,type_ignores=[]),'seed-only','exec'),ns);return ns
x=extract();T0=np.eye(4);T1=np.eye(4);T1[:3,3]=[1,0,0];T1[:3,:3]=Rotation.from_euler('z',.2).as_matrix()
t=1_000_000_000;h=t+50_000_000;scan=t+100_000_000;history=collections.deque([(t,T0),(scan,T1)])
Lh,_=x['interp'](history,h);assert np.allclose(Lh[:3,3],[.5,0,0])
W=np.eye(4);W[:3,3]=[10,20,1];G=W.copy();G[:3,3]+=G[:3,:3]@x['BASE']
seed,info=x['hf_seed'](history,[(h,10,G)],scan,T1,11)
assert np.allclose(seed,W@np.linalg.inv(Lh)@T1) and info['lio_bracket_ns']==[t,scan]
assert x['hf_seed'](history,[(h,12,G)],scan,T1,11) is None
assert x['hf_seed'](history,[(scan+1,9,G)],scan,T1,11) is None
assert x['hf_seed'](history,[(t-600_000_000,9,G)],scan,T1,11) is None
assert x['interp'](history,t-1) is None
print('past feedback, SE3 bracket, base-center lever arm, and future/stale rejection passed')
