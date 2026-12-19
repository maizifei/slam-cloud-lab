#!/usr/bin/env python3
"""Read only the normalized GNSS messages; no truth, no network data."""
import collections,json,pathlib,sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix

root=pathlib.Path('i2nav_ready')
out=pathlib.Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
c=json.loads((root/'contract.json').read_text())
meta=json.loads((root/'conversion.json').read_text())
base=meta['start_ns']/1e9
topics=[c['gps_primary_topic'],c['gps_secondary_topic']]
def validate(m):
    if m.status.status<0 or not np.isfinite([m.latitude,m.longitude,m.altitude]).all() or abs(m.latitude)>90 or abs(m.longitude)>180:
        return False,'invalid_status_or_coordinates'
    C=np.asarray(m.position_covariance,dtype=float).reshape(3,3)
    if m.position_covariance_type==0 or not np.isfinite(C).all():return False,'unknown_covariance'
    C=(C+C.T)/2
    if np.linalg.eigvalsh(C).min()<=0:return False,'nonpositive_covariance'
    if np.any(C.diagonal()>[25,25,100]):return False,'sigma_limit'
    return True,'eligible'
bag_path=root/'gnss_full' if (root/'gnss_full'/'metadata.yaml').is_file() else root/'bag'
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag_path),storage_id='sqlite3'),rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
data={k:[] for k in topics}
while reader.has_next():
    topic,raw,t=reader.read_next()
    m=deserialize_message(raw,NavSatFix)
    ts=m.header.stamp.sec+m.header.stamp.nanosec/1e9
    ok,reason=validate(m)
    C=np.asarray(m.position_covariance).reshape(3,3)
    data[topic].append((ts,(t/1e9)-base,int(m.status.status),int(m.position_covariance_type),ok,reason,C.diagonal().tolist()))
del reader
def summarize(rows):
    d=np.array([r[0] for r in rows])
    good=[r for r in rows if r[4]]
    sig=np.sqrt(np.asarray([r[6] for r in good])) if good else np.empty((0,3))
    cadence=np.diff(d)
    return {'messages':len(rows),'eligible':len(good),'status_histogram':dict(collections.Counter(r[2] for r in rows)),'covariance_type_histogram':dict(collections.Counter(r[3] for r in rows)),'quality_reasons':dict(collections.Counter(r[5] for r in rows)),'monotonic':bool(len(d)>1 and np.all(cadence>0)),'median_interval_s':float(np.median(cadence)) if len(cadence) else None,'max_interval_s':float(cadence.max()) if len(cadence) else None,'eligible_sigma_enu_m_p50':np.median(sig,axis=0).tolist() if len(sig) else None,'eligible_sigma_enu_m_p95':np.percentile(sig,95,axis=0).tolist() if len(sig) else None}
res={k:{'full':summarize(v),'short_0_120s':summarize([r for r in v if 0<=r[1]<120])} for k,v in data.items()}
res['source_bag']=str(bag_path)
res['semantics']='NavSatFix status >=0 is a valid fix, not evidence of RTK fixed. Covariance PSD required; horizontal sigma <=5 m, vertical <=10 m. OEM7 only is primary; F9P audited but not fused.'
(out/'gnss_audit.json').write_text(json.dumps(res,indent=2,allow_nan=False)+'\n')
print(json.dumps(res,allow_nan=False),flush=True)
p=res[topics[0]]
assert p['full']['monotonic'] and p['short_0_120s']['eligible']>=50,'not enough eligible primary fixes for 120s fusion; inspect audit'
assert .85<=p['full']['median_interval_s']<=1.15,'unexpected primary rate'
