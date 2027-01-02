"""Causal replay-admission audit on native record-order data, never on reference."""
import hashlib,json,sys,sqlite3,struct
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
def read(p):return R.read(p)
def lock(n,p):
 x=read(H/'INPUT_LOCK.json')[n];R.meta(x);R.tree(x,p)
def imu(b):
 assert b[:4]==b'\0\1\0\0';n=struct.unpack_from('<I',b,12)[0];off=4+((16+n-4+7)//8*8);assert len(b)-off==37*8
 x=struct.unpack_from('<37d',b,off);return x[13:16]+x[25:28]
def qualify(ds,source):
 src=source/'native';q=read(src/'report.json');mag=ds=='MAG4D'
 db=src/'measurements.sqlite3';assert R.sha(db)==q['measurement_cdr_tape_sha256' if mag else 'tape_sha256']
 it='/livox/imu' if mag else '/os_cloud_node/imu/data_raw';lt='/lio/odom'
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
  raw=c.execute('SELECT header_ns,record_ns,cdr FROM measurements WHERE topic=? ORDER BY record_ns,id',(it,)).fetchall()
  lr=c.execute('SELECT header_ns,record_ns FROM measurements WHERE topic=? ORDER BY record_ns,id',(lt,)).fetchall()
 t0,r0=raw[0][:2];t=np.array([x[0] for x in raw],np.int64);r=np.array([x[1] for x in raw],np.int64);x=np.array([imu(a[2]) for a in raw])
 assert np.all(np.diff(t)>0) and np.all(np.diff(r)>=0)
 l=[a.split() for a in (src/'lio-ns.txt').read_text().splitlines()];h=np.array([int(a[0]) for a in l],np.int64);p=np.array([a[1:4] for a in l],float);lr=dict(lr);assert set(h.tolist())==set(lr)
 ar=np.array([lr[a] for a in h],np.int64);rate=200 if mag else 100
 def window(s,d,first):
  a=t0+int(s*1e9);b=a+int(d*1e9);decision=r0+int((s+d+.5)*1e9)
  # Fixed bounded receipt grace, never use records after the decision.
  i,j=np.searchsorted(t,[a,b]);k,m=np.searchsorted(h,[a,b]);v=x[i:j][r[i:j]<=decision];z=p[k:m][ar[k:m]<=decision]
  n=len(v);mean=v[:,3:].mean(0) if n else np.zeros(3)
  q=dict(start_s=s,duration_s=d,decision_record_ns=decision,imu_samples=n,lio_samples=len(z),acc_std=float(np.linalg.norm(v[:,3:].std(0))) if n else None,gyro_rms=float(np.sqrt((v[:,:3]**2).sum(1).mean())) if n else None,gravity_norm=float(np.linalg.norm(mean)) if n else None,lio_span=float(np.max(np.linalg.norm(z-z[0],axis=1))) if len(z) else None,imu_not_arrived=int(j-i-n),lio_not_arrived=int(m-k-len(z)))
  q['pass']=bool(n>=.875*rate*d and q['acc_std']<=.2 and q['gyro_rms']<=.03 and 9.5<=q['gravity_norm']<=10.1 and (first and (not len(z) or q['lio_span']<=.08) or not first and len(z)>=10 and q['lio_span']<=.08))
  return q
 initial=window(0,1,True);checks=[initial];selected=initial if initial['pass'] else None
 if selected is None:
  for s in np.arange(0,min(298.,(t[-1]-t0)*1e-9-2),.5):
   z=window(float(s),2,False);checks.append(z)
   if z['pass']:selected=z;break
 plan=dict(stage='completed',dataset=ds,first_header_ns=t0,first_record_ns=r0,initial=initial,selected=selected,checks=len(checks),decision='initial_quasi_static' if selected is initial else 'delayed_stationary_candidate' if selected else 'blocked_no_qualified_window',reference_used=False,uses_only_packets_arrived_at_decision=True,production_online_gate=False,formal_accuracy=False,promotion=False)
 if selected:
  cut=t0+round(selected['start_s']*1e9);ix=int(np.searchsorted(t,cut));plan.update(cut_header_ns=int(t[ix]),cut_record_ns=int(r[ix]),gate_latency_s=(selected['decision_record_ns']-r0)*1e-9,minimum_buffer_delay_s=(selected['decision_record_ns']-int(r[ix]))*1e-9,stationary_not_certified=selected is initial)
 return plan,checks
def run(ds,seq,source,out):
 out.mkdir(parents=True,exist_ok=True);name=('map5AJ-MAG4D-' if ds=='MAG4D' else 'map5AFR1-FPV2-')+seq+'-native-LIO';lock(name,source)
 p,q=qualify(ds,source);p['sequence']=seq;R.write(out/'report.json',p);R.write(out/'checks.json',q);print(json.dumps(p,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
