"""Source-only deterministic paired experiment plan. No ROS imports or reference."""
import collections,hashlib,json,math,sqlite3,struct,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
I='/livox/imu';L='/lio/odom';G='/rtk/fixed'
def read(p):return json.loads(Path(p).read_text())
def sha(p):
 with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def epoch(b):
 assert b[:4]==b'\0\1\0\0';s,n=struct.unpack_from('<iI',b,4);assert 0<=n<1e9
 return s*10**9+n
def fix(b):
 # Native CDR semantic offsets, as in the previously qualified FPV2 geo probe.
 s=epoch(b);l=struct.unpack_from('<I',b,12)[0];i=16+l;status=struct.unpack_from('<b',b,i)[0]
 i=4+((i+1-4+1)//2*2)+2;i=4+((i-4+7)//8*8)
 v=struct.unpack_from('<12d',b,i);ctype=b[i+96]
 C=np.array(v[3:]).reshape(3,3);lla=np.array(v[:3])
 valid=bool(status>=0 and ctype>0 and np.isfinite(lla).all() and abs(lla[0])<=90 and abs(lla[1])<=180 and np.isfinite(C).all() and min(np.linalg.eigvalsh((C+C.T)*.5))>0)
 sig=np.sqrt(np.diag(C)) if valid else None
 return s,status,lla,C,valid,sig
def load_plan(dataset,seq,mode,path):
 assert dataset in ('FPV2','MAG4D') and mode in ('H','G-raw','G-filtered','G-wide')
 mag=dataset=='MAG4D';src=path/'native';q=read(src/'report.json')
 assert q['stage']=='completed' and q['native_lio_delivery_gate'] and not q['promotion']
 db=src/'measurements.sqlite3';assert sha(db)==q['measurement_cdr_tape_sha256' if mag else 'tape_sha256']
 rawimu=I if mag else '/os_cloud_node/imu/data_raw';fixname='/ublox_gps_node/fix' if mag else '/3dm_ins/gnss_right/fix'
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
  rows=list(c.execute('SELECT topic,record_ns,header_ns,cdr FROM measurements WHERE topic IN (?,?,?) ORDER BY record_ns,id',(rawimu,L,fixname)))
  status=list(c.execute("SELECT record_ns,header_ns,raw FROM native_status WHERE topic='/3dm_ins/gnss_right/fix_info' ORDER BY record_ns,id")) if not mag else []
 ims=[(r,t,b) for n,r,t,b in rows if n==rawimu];li=[(r,t,b) for n,r,t,b in rows if n==L];gs=[(r,t,b) for n,r,t,b in rows if n==fixname]
 for a in (ims,li,gs):
  assert all(epoch(b)==t for r,t,b in a) and all(b[1]>a[1] and b[0]>=a[0] for a,b in zip(a,a[1:]))
 assert len(ims)>1000 and len(li)>100 and len(gs)>30
 if not mag:
  schema=read(src/'status-schemas.json')['/3dm_ins/gnss_right/fix_info']
  assert schema['msgtype'].endswith('/GNSSFixInfo') and 'uint8 FIX_RTK_FIXED = 6' in schema['definition'] and 'uint8 FIX_RTK_FLOAT = 5' in schema['definition']
  assert len(status)==len(gs) and all(h is None and len(raw)==4 for r,h,raw in status)
  assert all(abs(r-s[0])<=15_000_000 for (r,t,b),s in zip(gs,status))
 data=[(I,r,b) for r,t,b in ims];terminal=[]
 for r,t,b in li:
  if t+80_000_000>ims[-1][1] or r>ims[-1][0]:terminal.append(t)
  else:data.append((L,r,b))
 decisions=[];gd=[]
 for i,(r,t,b) in enumerate(gs):
  h,st,lla,C,good,sig=fix(b);assert h==t
  code=None if mag else status[i][2][0];sr=None if mag else status[i][0]
  take=mode!='H';reason='raw_control' if take else 'H_control'
  delivery=r
  if mode=='G-filtered':
   assert not mag and seq in ('ugv_campus00','ugv_transition01')
   eligible=(code==6 if seq=='ugv_campus00' else code in (5,6)) and good and max(sig[:2])<=(1.0 if seq=='ugv_campus00' else 3.0) and sig[2]<=5.0
   take=bool(eligible);reason='selected_source_status_covariance' if take else 'source_status_or_covariance_rejected'
   # Headerless status is never assumed simultaneous. Use verified nearest
   # record association and only release observation once both have arrived.
   delivery=max(r,sr)
  if take:gd.append((G,delivery,b))
  decisions.append(dict(index=i,header_ns=t,source_record_ns=r,delivery_record_ns=delivery,fix_info_record_ns=sr,fix_type=code,reported_sigma_m=sig.tolist() if sig is not None else None,admitted=take,reason=reason))
 if mode!='H':assert gd
 assert len(data)-len(ims)==len(li)-len(terminal)
 z=dict(dataset=dataset,sequence=seq,mode=mode,source_LIO_count=len(li),selected_LIO_count=len(li)-len(terminal),terminal_lio_excluded_ns=terminal,imu_count=len(ims),GNSS_source_count=len(gs),GNSS_input_count=len(gd),native_IMU_CDR_exact=True,GNSS_CDR_exact=True,source_GNSS_raw_alias_not_fixed_certificate=True,reference_or_map_used=False,heading_input_used=False,GNSS_zero_lever_arm_diagnostic=True,antenna_clock_and_pose_origin_uncertified=True,promotion=False,formal_accuracy=False,status_record_association_max_ms=max((abs(a[0]-b[0])/1e6 for a,b in zip(gs,status)),default=None),status_counts=dict(collections.Counter(x['fix_type'] for x in decisions if x['fix_type'] is not None)),GNSS_dispositions=dict(collections.Counter(x['reason'] for x in decisions)),imu_span_s=(ims[-1][1]-ims[0][1])/1e9)
 return data,gd,z,decisions
if __name__=='__main__':
 ds,seq,mode,path=sys.argv[1:];a,b,z,d=load_plan(ds,seq,mode,Path(path));print(json.dumps(z,allow_nan=False))
