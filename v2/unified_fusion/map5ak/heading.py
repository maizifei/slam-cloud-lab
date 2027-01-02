"""Offline raw dual antenna status audit. Headerless TOW is not a sensor timestamp."""
import collections,json,math,sqlite3,struct,sys
from pathlib import Path
import numpy as np
import tape
def wrap(x):return np.arctan2(np.sin(x),np.cos(x))
def run(d):
 src=d/'native';q=tape.read(src/'report.json');db=src/'measurements.sqlite3';assert tape.sha(db)==q['tape_sha256']
 schema=tape.read(src/'status-schemas.json')['/3dm_ins/nav/dual_antenna_status'];assert schema['msgtype'].endswith('/GNSSDualAntennaStatus')
 assert 'float32 gps_tow' in schema['definition'] and 'float32 heading_uncertainty' in schema['definition']
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
  rows=list(c.execute("SELECT record_ns,header_ns,raw FROM native_status WHERE topic='/3dm_ins/nav/dual_antenna_status' ORDER BY record_ns,id"))
 assert rows and all(t is None and len(b)==16 for r,t,b in rows)
 values=[(r,*struct.unpack('<fffBBBB',b)) for r,t,b in rows]
 # Repeated filter outputs at same TOW must not masquerade as independent measurements.
 unique={};groups=collections.Counter()
 for r,tow,h,unc,fix,v1,v2,ant in values:
  if not all(np.isfinite([tow,h,unc])):continue
  groups[fix]+=1
  if (tow not in unique) and v1 and v2 and ant and unc>0:unique[tow]=(r,h,unc,fix)
 a=np.array(list(unique.values()),float);u=np.array([x[2] for x in unique.values()])
 return dict(sequence=q['sequence'],rows=len(rows),distinct_valid_tow=len(unique),raw_fix_type_counts=dict(groups),reported_heading_uncertainty_raw_percentiles=np.percentile(u,[5,50,95]).tolist() if len(u) else None,headerless=True,TOW_week_and_heading_frame_uncertified=True,heading_uncertainty_unit_not_assumed=True,fix_type_enum_unverified=True,heading_factor_admitted=False)
if __name__=='__main__':
 q=[run(Path(x)) for x in sys.argv[1:]];print(json.dumps(q,indent=2,allow_nan=False))
