"""Circle02 fixed 180 s outage or 20 s map cadence from exact accepted AN tape."""
import sys,shutil
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5aq'));import map_arm as ma
p=ma.p;I,L,A,M=ma.I,ma.L,ma.A,ma.M
def prep(arm,source,match,base,out):
 import rosbag2_py as rb
 seq='circle_day_fwd_rev_02';assert arm in ('M-gap180','M-sparse20')
 ma.prep(seq,'M',source,match,base,out)
 schedule=p.read(out/'schedule.json');plan=p.read(out/'plan.json');src=p.read(out/'source.json');q=p.read(out/'input.json');rows=schedule['observations'];assert len(rows)==152
 if arm=='M-gap180':
  c=(plan['gap_start_ns']+plan['gap_end_ns'])//2;start,end=c-90*10**9,c+90*10**9
  keep=[x for x in rows if not start<=x['source_ns']<end]
  plan.update(gap_start_ns=start,gap_end_ns=end)
 else:
  keep=[]
  for x in rows:
   if not keep or x['source_ns']-keep[-1]['source_ns']>=20*10**9:keep.append(x)
 assert len(keep)<len(rows) and len(keep)>20
 allowed={x['source_ns'] for x in keep};drop=[x for x in rows if x['source_ns'] not in allowed]
 data=[x for x in p.rows(out/'bag') if x[0]!=M or p.epoch(x[2]) in allowed]
 shutil.rmtree(out/'bag')
 topics=[I,L,A,M];w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
 for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
 for n,t,z in data:w.write(n,z,t)
 del w
 assert list(p.rows(out/'bag'))==data;new=p.fingerprint(data);assert all(new[n]==q[n] for n in (I,L,A)) and new[M]['count']==len(keep)
 p.write(out/'input.json',new);schedule.update(observations=keep,withheld=drop);p.write(out/'schedule.json',schedule)
 src['map_rows']=[x for x in src['map_rows'] if x['source_ns'] in allowed];p.write(out/'source.json',src)
 plan.update(arm=arm,clean_map_count=len(keep),scheduled_indices=[x['index'] for x in keep],removed_map_observations=len(drop),fixed_coverage_schedule=True,max_delivery_lag_s=max((x['delivery_ns']-x['source_ns'])*1e-9 for x in keep))
 p.write(out/'plan.json',plan);print(plan,flush=True)
if __name__=='__main__':prep(sys.argv[1],*map(Path,sys.argv[2:]))
