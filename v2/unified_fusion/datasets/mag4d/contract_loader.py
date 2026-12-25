"""Candidate dataset contract loader; independent of ROS and estimators."""
import json,hashlib,math
from pathlib import Path
def require(ok,msg):
    if not ok: raise ValueError(msg)
def load(root):
    root=Path(root)
    def read(n):
        require(Path(n).name==n,'unsafe contract path')
        return json.loads((root/n).read_text())
    spec=read('dataset-spec.json')
    require(spec['schema_version']==1 and spec['promotion'] is False,'unsupported candidate schema')
    docs={n:read(n) for n in spec['contracts']}
    c=docs['calibration-source.json'];s=docs['sensor-contract.json'];r=docs['reference-contract.json']
    for k,v in c.items():
        if not k.startswith('T_') or v is None:continue
        require(len(v)==16 and all(math.isfinite(x) for x in v) and v[12:]==[0,0,0,1],k)
        for i in range(3):
            for j in range(3):
                require(abs(sum(v[4*i+h]*v[4*j+h] for h in range(3))-(i==j))<1e-5,k+' rotation')
        a,b,d,e,f,g,h,i,j=[v[4*x+y] for x in range(3) for y in range(3)]
        require(abs(a*(f*j-g*i)-b*(e*j-g*h)+d*(e*i-f*h)-1)<1e-5,k+' determinant')
    a,b=c['T_lidar_imu'],c['T_imu_lidar']
    require(all(abs(sum(a[4*i+k]*b[4*k+j] for k in range(4))-(i==j))<1e-8 for i in range(4) for j in range(4)),'inverse mismatch')
    require(s['imu']['raw_acceleration_unit']=='g' and s['imu']['normalized_unit']=='m/s^2' and 9.7<s['imu']['scale']<9.9,'IMU unit')
    require(s['lidar']['header']=='scan_start' and s['lidar']['point_time']=='absolute_epoch_ns_float64','time contract')
    require(r['reference_evaluation_only'] is True,'reference isolation')
    seq=docs['sequence-catalog.json']['sequences'];inv=read('inventory.json')
    require(len(seq)==len({x['sequence'] for x in seq}) and {x['sequence'] for x in seq}=={x['sequence'] for x in inv['sequences']},'sequence inventory mismatch')
    require(docs['benchmark-tracks.json']['promotion'] is False,'premature promotion')
    return spec,docs
def fingerprint(root):
    spec,docs=load(root)
    # Mutable qualification status is not part of normalized sensor identity.
    payload={k:docs[k] for k in ('calibration-source.json','sensor-contract.json','reference-contract.json')}
    return hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def super_lio(root):
    _,d=load(root);c=d['calibration-source.json']['T_imu_lidar'];s=d['sensor-contract.json']
    return {'lio.ros.lidar_topic':'/mag4d/custom','lio.ros.imu_topic':s['imu']['topic'],'lio.sensor.lidar_type':1,'lio.sensor.imu_type':0,'lio.extrinsic.lidar_imu':[c[3],c[7],c[11]]+[c[4*i+j] for j in range(3) for i in range(3)]}
