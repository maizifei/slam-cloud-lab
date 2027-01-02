"""Posthoc held-out diagnostic; no reference is read by replay jobs."""
import csv,math,sys,json
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
sys.path.insert(0,str(U/'map5ak'));import tape
from receipt import read,write
def ts(x):
 v=Decimal(str(x));return int(v if abs(v)>=Decimal('1e15') else v*Decimal(10**9))
def track(path,mag=False):
 if mag:
  with path.open(encoding='utf-8-sig') as f:
   rows=list(csv.DictReader(f))
  raw=[[r[k] for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for r in rows]
 else:raw=[s.split() for s in path.read_text().splitlines() if s.strip() and not s.strip().startswith('#')]
 assert len(raw)>20 and all(len(r)==8 for r in raw)
 t=np.array([ts(r[0]) for r in raw],np.int64);v=np.array([r[1:] for r in raw],float)
 assert np.all(np.diff(t)>0) and np.isfinite(v).all() and np.max(abs(np.linalg.norm(v[:,3:],axis=1)-1))<.02
 return t,v
def interp(z,x,tol):
 t,v=z;j=int(np.searchsorted(t,x))
 if j<len(t) and t[j]==x:
  return v[j,:3],Rotation.from_quat(v[j,3:]).as_matrix()
 if j==0 or j==len(t) or max(x-int(t[j-1]),int(t[j])-x)>tol:return None
 f=(x-int(t[j-1]))/int(t[j]-t[j-1]);rv=Rotation.from_quat(v[j-1:j+1,3:]);return (1-f)*v[j-1,:3]+f*v[j,:3],Slerp([0,1],rv)([f]).as_matrix()[0]
def yawfit(x,y):
 a=x-x.mean(0);b=y-y.mean(0)
 theta=math.atan2(float(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0])),float(np.sum(a[:,:2]*b[:,:2])))
 A=Rotation.from_euler('z',theta).as_matrix();return A,y.mean(0)-A@x.mean(0)
def metric(e):
 e=np.asarray(e);return dict(n=len(e),rmse_m=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))),horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))),p95_m=float(np.percentile(np.linalg.norm(e,axis=1),95)))
def run(ds,seq,paired,refroot,out):
 out.mkdir(parents=True,exist_ok=True);q=dict(stage='inputs',dataset=ds,sequence=seq,formal_accuracy=False,promotion=False,reference_used_only_posthoc=True,reference_independence_certified=False,reference_origin_and_lever_uncertified=True)
 try:
  ar={}; locks=R.read(H/'INPUT_LOCK.json')
  for mode in ('H','G-raw','G-filtered','G-wide'):
   p=paired/f'map5AK-{ds}-{seq}-{mode}'/'arm'
   if not p.parent.is_dir():continue
   lock=locks[p.parent.name];R.meta(lock);R.tree(lock,p.parent)
   if not(p/'report.json').is_file():continue
   rep=R.read(p/'report.json')
   if rep.get('stage')=='completed' and rep.get('exact_input_delivery'):ar[mode]=(p,rep)
  q['available_arms']=list(ar)
  if 'H' not in ar or not any(k.startswith('G-') for k in ar):
   q.update(stage='blocked',reason='H or all G variants did not complete required replay gate');return
  q['excluded_arms']=[k for k in ('G-raw','G-filtered','G-wide') if (paired/f'map5AK-{ds}-{seq}-{k}').exists() and k not in ar];q['graph_gate_false_arms']=[k for k,(p,r) in ar.items() if k!='H' and not r['gnss_graph_gate']]
  Hdir,hr=ar['H'];hi=R.read(Hdir/'input.json')
  L=track(Hdir/'run/lio_local.tum');tracks={'pure_LIO':L}
  q['arm_gates']={}
  for k,(p,rep) in ar.items():
   x=R.read(p/'input.json');assert all(x[n]==hi[n] for n in (tape.I,tape.L))
   assert (p/'run/lio_local.tum').read_bytes()==(Hdir/'run/lio_local.tum').read_bytes() or np.array_equal(track(p/'run/lio_local.tum')[1],L[1]) and np.array_equal(track(p/'run/lio_local.tum')[0],L[0])
   tracks[k]=track(p/'run/hf_local.tum');q['arm_gates'][k]=dict(actual_GNSS_factors=rep['actual_GNSS_factors'],graph_gate=rep['gnss_graph_gate'],continuity_gate=rep['continuity_gate'],heading_locked=rep['summary']['heading_locked'])
  mag=ds=='MAG4D'
  if mag:
   key='map5AL-MAG4D-'+seq+'-paired-score';lock=locks[key];R.meta(lock);R.tree(lock,refroot)
   ref=refroot/'official-reference.csv';q['reference_receipt']=R.read(refroot/'report.json')['reference_receipt'];assert R.sha(ref)==q['reference_receipt']['sha256']
  else:
   key='map5AHR1-FPV2-'+seq+'-gnss-contract';lock=R.read(H/'INPUT_LOCK.json')[key];R.meta(lock);R.tree(lock,refroot)
   ref=refroot/'official-reference.tum';q['reference_receipt']=R.read(refroot/'report.json')['reference_receipt'];assert R.sha(ref)==q['reference_receipt']['sha256']
  rt=track(ref,mag);start=max(int(z[0][0]) for z in tracks.values());end=min(int(z[0][-1]) for z in tracks.values())
  start=max(start,int(rt[0][0]));end=min(end,int(rt[0][-1]));assert end>start+30_000_000_000
  # Single LIO-to-H transform at earliest common state, no reference used.
  first=None
  for t in range((start//10**9+1)*10**9,min(end,start+5*10**9),100_000_000):
   x=interp(L,t,200_000_000);y=interp(tracks['H'],t,200_000_000)
   if x is not None and y is not None:
    BR=y[1]@x[1].T;Bt=y[0]-BR@x[0];first=t;break
  assert first is not None
  samples=[]
  for t in range(((first+10**9-1)//10**9)*10**9,end+1,10**9):
   refpose=interp(rt,t,250_000_000)
   vals={k:interp(z,t,200_000_000) for k,z in tracks.items()}
   if refpose is None or any(x is None for x in vals.values()):continue
   d={k:z[0] for k,z in vals.items()};d['pure_LIO']=BR@d['pure_LIO']+Bt
   samples.append((t,refpose[0],d))
  q['common_samples']=len(samples);assert len(samples)>=30
  train=[];test=[]
  for seconds in (30,60):
   cut=first+seconds*10**9;train=[r for r in samples if r[0]<cut];test=[r for r in samples if r[0]>=cut]
   if len(train)>=10 and len(test)>=15 and np.max(np.linalg.norm(np.array([r[2]['H'] for r in train])-train[0][2]['H'],axis=1))>=5:break
  else:q.update(stage='blocked',reason='insufficient early prefix excitation or disjoint reference support');return
  A,b=yawfit(np.array([r[2]['H'] for r in train]),np.array([r[1] for r in train]))
  result={k:[] for k in tracks};rows=[]
  for t,ref,d in test:
   errors={k:(A@v+b-ref).tolist() for k,v in d.items()};rows.append(dict(epoch_ns=t,errors_xyz_m=errors))
   for k,v in errors.items():result[k].append(v)
  q.update(stage='completed',train_epochs=len(train),heldout_epochs=len(test),train_duration_s=seconds,alignment_first_ns=first,alignment_H_to_reference_yaw_only=True,H_to_reference_R=A.tolist(),H_to_reference_t=b.tolist(),LIO_to_H_R=BR.tolist(),LIO_to_H_t=Bt.tolist(),common_H_derived_alignment=True,metrics={k:metric(v) for k,v in result.items()},HF_H_training=metric([A@r[2]['H']+b-r[1] for r in train]))
  R.write(out/'score-rows.json',rows)
 finally:R.write(out/'report.json',q);print(json.dumps(q,allow_nan=False),flush=True)
if __name__=='__main__':run(*sys.argv[1:3],*map(Path,sys.argv[3:]))
