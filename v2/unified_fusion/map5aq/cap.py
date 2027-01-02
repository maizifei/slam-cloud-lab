"""Raw Transition01 with only source covariance gate aligned to existing 10 m HF cap."""
import sys,shutil
from pathlib import Path
from driver import ak,H,U
R=ak['receipt'];p=ak['p'];G=ak['G'];I=ak['I'];L=ak['L']
def prep(source,raw,out):
 import rosbag2_py as rb
 seq='ugv_transition01';key='map5AK-FPV2-'+seq+'-G-raw';lock=R.read(H/'INPUT_LOCK.json')[key];R.meta(lock);R.tree(lock,raw)
 ak['prep']('FPV2',seq,'G-raw',source,out)
 q=p.read(out/'input.json');assert q==p.read(raw/'arm/input.json')
 z=p.read(out/'gnss-dispositions.json');reject={d['header_ns'] for d in z if d['reported_sigma_m'] is None or max(d['reported_sigma_m'])>10}
 assert len(reject)==97
 for d in z:
  if d['header_ns'] in reject:d.update(admitted=False,reason='source_sigma_over_existing_10m_cap_or_invalid')
 data=[x for x in p.rows(out/'bag') if x[0]!=G or p.epoch(x[2]) not in reject];shutil.rmtree(out/'bag')
 w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
 for n,typ in [(I,'sensor_msgs/msg/Imu'),(L,'nav_msgs/msg/Odometry'),(G,'sensor_msgs/msg/NavSatFix')]:w.create_topic(rb.TopicMetadata(id=0,name=n,type=typ,serialization_format='cdr'))
 for n,t,b in data:w.write(n,b,t)
 del w
 assert list(p.rows(out/'bag'))==data;new=p.fingerprint(data);assert all(new[n]==q[n] for n in (I,L)) and new[G]['count']==q[G]['count']-len(reject)
 p.write(out/'input.json',new);p.write(out/'gnss-dispositions.json',z)
 sp=p.read(out/'source-plan.json');sp.update(candidate='G-cap10',GNSS_input_count=new[G]['count'],excluded_source_sigma_count=len(reject),raw_source_CDR_preserved=True,source_sigma_cap_m=10.,profile_delta={},GNSS_dispositions={'raw_control':new[G]['count'],'source_sigma_over_existing_10m_cap_or_invalid':len(reject)})
 p.write(out/'source-plan.json',sp)
if __name__=='__main__':prep(*map(Path,sys.argv[1:]))
