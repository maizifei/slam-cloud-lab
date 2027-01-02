"""Source-only static-window screening and actual HF tilt/drift receipts."""
import csv,sys,struct,json,sqlite3,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
def lock(n,p):
 x=R.read(H/'INPUT_LOCK.json')[n];R.meta(x);R.tree(x,p)
def imu(b):
 assert b[:4]==b'\0\1\0\0';n=struct.unpack_from('<I',b,12)[0];off=4+((16+n-4+7)//8*8);assert len(b)-off==37*8
 x=struct.unpack_from('<37d',b,off);return x[13:16]+x[25:28]
def quiet(source):
 src=source/'native';r=R.read(src/'report.json');db=src/'measurements.sqlite3';assert R.sha(db)==r['measurement_cdr_tape_sha256']
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
  raw=c.execute("select header_ns,cdr from measurements where topic='/livox/imu' order by id").fetchall()
 t0=raw[0][0];t=np.array([x[0]-t0 for x in raw],np.int64)*1e-9;x=np.array([imu(a[1]) for a in raw])
 l=[a.split() for a in (src/'lio-ns.txt').read_text().splitlines()];lt=(np.array([int(a[0]) for a in l],np.int64)-t0)*1e-9;p=np.array([a[1:4] for a in l],float)
 def stats(s,d):
  i,j=np.searchsorted(t,[s,s+d]);k,m=np.searchsorted(lt,[s,s+d]);v=x[i:j];z=p[k:m]
  return dict(start_s=float(s),duration_s=d,imu_samples=len(v),lio_samples=len(z),accel_mean=v[:,3:].mean(0).tolist(),accel_std_norm=float(np.linalg.norm(v[:,3:].std(0))),gyro_rms=float(np.sqrt((v[:,:3]**2).sum(1).mean())),lio_span_m=float(np.max(np.linalg.norm(z-z[0],axis=1))) if len(z)>0 else None)
 start=[stats(0,d) for d in (.5,1.,2.)]
 elig=[]
 for s in np.arange(0,min(lt[-1]-2,300),.5):
  q=stats(s,2.)
  if q['imu_samples']>=350 and q['lio_samples']>=10 and q['lio_span_m']<=.08 and q['accel_std_norm']<=.2 and q['gyro_rms']<=.03:elig.append(q)
 return dict(first_imu_ns=int(t0),initial=start,earliest_qualified=elig[0] if elig else None,all_qualified=elig,scan_rule=dict(window_s=2.,step_s=.5,limit_s=300,min_imu=350,min_lio=10,max_lio_span_m=.08,max_acc_std_mps2=.2,max_gyro_rms_radps=.03),reference_used=False)
def run(seq,source,base,actual,out):
 out.mkdir(parents=True,exist_ok=True)
 lock('map5AJ-MAG4D-'+seq+'-native-LIO',source);lock('map5AK-MAG4D-'+seq+'-H',base);lock('map5AQ-MAG4D-'+seq+'-M',actual)
 z=quiet(source);a=R.read(actual/'arm/report.json');q=a['plan'];t=q['approval_ns']/1e9;T=np.array(a['actual_T_map_HF_world'])
 d=actual/'arm/run';inn=list(csv.DictReader((d/'map_prior_innovation.csv').open()));accepted=[float(r['epoch'])-t for r in inn if r['pass']=='1']
 def traces(run):
  rows=list(csv.DictReader((run/'reference_alignment.csv').open()));bias=list(csv.DictReader((run/'optimized_state.csv').open()));v=[]
  for s in (0,30,120,240,300,400,600,800,1000):
   r=min(rows,key=lambda x:abs(float(x['timestamp'])-t-s));b=min(bias,key=lambda x:abs(float(x['timestamp'])-float(r['timestamp'])))
   if abs(float(r['timestamp'])-t-s)>1:continue
   v.append(dict(epoch_s=s,alignment_rpy_deg=Rotation.from_quat([float(r[k]) for k in ('qx','qy','qz','qw')]).as_euler('xyz',degrees=True).tolist(),alignment_xyz_m=[float(r[x]) for x in ('tx','ty','tz')],accel_bias_mps2=[float(b[x]) for x in ('bax','bay','baz')]))
  return v
 z.update(stage='completed',sequence=seq,anchor_rpy_deg=Rotation.from_matrix(T[:3,:3]).as_euler('xyz',degrees=True).tolist(),map_candidates=len(inn),map_graph_accepted=len(accepted),last_accepted_after_approval_s=max(accepted),original_H_trace=traces(base/'arm/run'),actual_M_trace=traces(d),source_only_window_not_calibration=True,formal_accuracy=False,promotion=False)
 R.write(out/'report.json',z);print(json.dumps(z,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
