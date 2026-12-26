#!/usr/bin/env python3
"""Replay actual common HF with one immutable frontend tape; per-arm strict audit."""
import collections as C, csv, hashlib, json, math, os, sqlite3, statistics, struct, subprocess, sys, time
from pathlib import Path
import numpy as np,yaml
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'p2d'))
import fpv2_replay as d1
from r1_replay import start_gate
IMU='/livox/imu';GNSS='/rtk/fixed';LIO='/lio/odom'
CASES=json.loads((HERE/'cases.json').read_text())['cases']
def write(p,q):p.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
def tape(path):
 db,=path.glob('*.db3');ts=C.defaultdict(list);rr=C.defaultdict(list);hh=C.defaultdict(hashlib.sha256);h=hashlib.sha256()
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
  topics={i:(n,t,f) for i,n,t,f in c.execute('SELECT id,name,type,serialization_format FROM topics')}
  for i,r,d in c.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id'):
   n,t,f=topics[i];assert f=='cdr' and d[:2] in (b'\x00\x01',b'\x00\x00')
   s,ns=struct.unpack_from(('<' if d[1]==1 else '>')+'iI',d,4);assert 0<=ns<10**9
   ts[n].append(s*10**9+ns);rr[n].append(r);a=json.dumps([n,t,f,r],separators=(',',':')).encode();b=struct.pack('>Q',len(a))+a+struct.pack('>Q',len(d))+d;hh[n].update(b);h.update(b)
 summary={}
 for k,v in ts.items():
  dt=np.diff(np.asarray(v,dtype=np.int64))*1e-9;assert len(dt) and min(dt)>0,k
  summary[k]=dict(count=len(v),median_interval_s=float(np.median(dt)),min_interval_s=float(min(dt)),max_interval_s=float(max(dt)),cdr_sha256=hh[k].hexdigest(),max_abs_record_header_s=max(abs(a-b) for a,b in zip(v,rr[k]))*1e-9)
 return dict(db_sha256=d1.sha(db),canonical_cdr_sha256=h.hexdigest(),topics=summary),ts
def seal(src,scene,normalized):
 a,_=tape(src/'full');b,_=tape(src/'no_gnss')
 assert set(a['topics'])=={IMU,LIO,GNSS} and set(b['topics'])=={IMU,LIO}
 assert all(a['topics'][k]==b['topics'][k] for k in (IMU,LIO))

 # The two immutable tapes must also preserve the exact normalized raw IMU and GNSS CDR bytes and record timestamps.
 native_db,=normalized.glob('*.db3')
 raw_hash={IMU:hashlib.sha256(),GNSS:hashlib.sha256()}
 with sqlite3.connect(native_db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as conn:
  for name,typ,f,r,d in conn.execute("SELECT t.name,t.type,t.serialization_format,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name IN ('/livox/imu','/ublox_gps_node/fix') ORDER BY m.timestamp,m.id"):
   k=GNSS if name=='/ublox_gps_node/fix' else name
   h=json.dumps([k,typ,f,r],separators=(',',':')).encode();raw_hash[k].update(struct.pack('>Q',len(h))+h+struct.pack('>Q',len(d))+d)
 assert all(raw_hash[k].hexdigest()==a['topics'][k]['cdr_sha256'] for k in raw_hash),'normalized CDR mismatch'

 c=CASES[scene]['counts'];assert a['topics'][IMU]['count']==c[IMU] and a['topics'][GNSS]['count']==c['/ublox_gps_node/fix']
 # Inspect actual standalone covariance and status on the frozen tape.
 from rclpy.serialization import deserialize_message
 from sensor_msgs.msg import NavSatFix
 db,=(src/'full').glob('*.db3');valid=0;sig=[]
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as conn:
  for raw, in conn.execute('SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=?',(GNSS,)):
   m=deserialize_message(raw,NavSatFix);cov=np.asarray(m.position_covariance).reshape(3,3)
   if m.status.status>=0 and m.position_covariance_type>0 and np.isfinite([m.latitude,m.longitude,m.altitude]).all() and abs(m.latitude)<=90 and abs(m.longitude)<=180 and np.isfinite(cov).all() and np.linalg.norm(cov-cov.T)<=1e-12*np.linalg.norm(cov) and np.min(np.linalg.eigvalsh(cov))>0:
    valid+=1;sig.append(np.sqrt(np.diag(cov)).tolist())
 write(src/'tape-lock.json',dict(scene=scene,full=a,no_gnss=b,normalized_imu_gnss_cdr_equal=True,standalone_valid=valid,standalone_invalid=c['/ublox_gps_node/fix']-valid,covariance_sigma_m_quantiles=np.quantile(sig,[0,.5,.95,1],axis=0).tolist() if sig else [],formal_admission=False))
def prepare(src,dest,arm):
 from shutil import copytree,copyfile
 lock=json.loads((src/'tape-lock.json').read_text());which='no_gnss' if arm=='no_gnss' else 'full'
 dest.mkdir();copytree(src/which,dest/'bag')
 assert tape(dest/'bag')[0]==lock[which]
 copyfile(src/'tape-lock.json',dest/'tape-lock.json')
 a=yaml.safe_load((HERE/'adapter.yaml').read_text());v=a['/rtk_hf_estimator']['ros__parameters']['adapter']
 v.update(motion_heading_policy='covariance_weighted_v1' if arm=='weighted' else 'unweighted_legacy')
 (dest/'adapter.yaml').write_text(yaml.safe_dump(a));copyfile(HERE/'core.yaml',dest/'core.yaml')
 qos={k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in lock[which]['topics']}
 (dest/'qos.yaml').write_text(yaml.safe_dump(qos))
 write(dest/'input.json',dict(arm=arm,scene=lock['scene'],tape=lock[which],formal_admission=False))
def replay(src,out):
 import rclpy
 from rclpy.node import Node
 q,ts=tape(src/'bag');receipt=json.loads((src/'input.json').read_text());assert q==receipt['tape']
 out.mkdir(exist_ok=True);d=out/'C00';d.mkdir(exist_ok=True)
 d1.TOPICS=list(ts)
 env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
 exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
 rclpy.init();node=Node('p2d2_start_gate');hf=player=None;ex={}
 with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
  try:
   hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(src/'core.yaml'),'--params-file',str(src/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
   player=subprocess.Popen(['ros2','bag','play',str(src/'bag'),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(src/'qos.yaml'),'--topics',*ts],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
   start_gate(node,(hf,player),out/'startup_gate.json',[d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum'])
   if receipt['arm']=='no_gnss':assert not node.get_publishers_info_by_topic(GNSS)
   started=time.monotonic()
   while player.poll() is None:
    assert hf.poll() is None and time.monotonic()-started<CASES[receipt['scene']]['duration_s']+180
    time.sleep(.15)
   ex.update(player_exit=player.returncode,estimator_alive=hf.poll() is None,wall_s=time.monotonic()-started)
   assert player.returncode==0 and ex['estimator_alive'];time.sleep(6)
  finally:
   d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();write(out/'execution.json',ex)
 assert ex['estimator_exit']==0
 assert tape(src/'bag')[0]==q
 write(out/'input-after.json',q)
def audit(src,out,reference):
 q,expected=tape(src/'bag');req=json.loads((src/'input.json').read_text());arm=req['arm'];scene=req['scene'];d=out/'C00'
 s=json.loads((d/'adapter_summary.json').read_text());p=json.loads((d/'extended_policy_receipt.json').read_text());pol=json.loads((d/'unified_policy_receipt.json').read_text());ex=json.loads((out/'execution.json').read_text());gate=json.loads((out/'startup_gate.json').read_text())
 lock=json.loads((src/'tape-lock.json').read_text())
 callbacks={}
 for k,f in [(IMU,'imu_received_ns.txt'),(GNSS,'gnss_received_ns.txt')]:
  a=[int(x) for x in (d/f).read_text().splitlines()] if (d/f).exists() else [];b=expected.get(k,[])
  callbacks[k]=dict(actual=len(a),expected=len(b),exact=a==b)
 a=np.loadtxt(d/'lio_local.tum',ndmin=2)
 callbacks[LIO]=dict(actual=len(a),expected=len(expected[LIO]),exact=len(a)==len(expected[LIO]) and bool(np.all(np.abs(a[:,0]-np.array(expected[LIO])*1e-9)<=1e-6)))
 raw=C.Counter();buf=C.Counter();errors=[];maxdt={}
 def item(n,t,k,dt):return n,round(float(t)*1e6),round(float(k)*1e6),round(float(dt)*1e6)
 for line in (d/'hf.log').open(errors='replace'):
  if 'HF_E2BR_ASSOC,' in line:
   n,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
   if n not in ('LioAbsolute','GNSS_standalone') or not all(math.isfinite(float(x)) for x in (t,k,dt)) or abs(float(dt))>.025000001 or float(g)!=.025 or int(ok)!=1:errors.append(line.strip());continue
   raw[item(n,t,k,dt)]+=1
  elif 'HF_DIAG_FACTOR,' in line:
   n,t,st,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
   if n not in ('LioAbsolute','GNSS_standalone') or st!='buffered' or not all(math.isfinite(float(x)) for x in (t,k,dt)) or abs(float(dt))>.025000001:errors.append(line.strip());continue
   buf[item(n,t,k,dt)]+=1;maxdt[n]=max(abs(float(dt)),maxdt.get(n,0))
 counts=C.Counter()
 for k,v in buf.items():counts[k[0]]+=v
 def track(name):
  f=d/name
  return np.loadtxt(f,ndmin=2) if f.exists() and f.stat().st_size else np.empty((0,8))
 tracks={'lio':a,'local':track('hf_local.tum'),'global':track('traj_online.txt')}
 def interp(x,t):
  if not len(x):return np.empty((len(t),3)),np.zeros(len(t),bool)
  j=np.searchsorted(x[:,0],t).clip(1,len(x)-1);ok=(t>=x[0,0])&(t<=x[-1,0])&(x[j,0]-x[j-1,0]<=.2)
  return np.column_stack([np.interp(t,x[:,0],x[:,i]) for i in (1,2,3)]),ok
 def align(x,y):
  u,_,v=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)));z=np.eye(3);z[-1,-1]=np.linalg.det(u@v);r=u@z@v
  return r,y.mean(0)-x.mean(0)@r
 def stats(x):
  if not len(x):return dict(rows=0,span=0,finite=True,monotonic=True)
  delta=np.diff(x[:,0]);return dict(rows=len(x),span=float(np.ptp(x[:,0])),finite=bool(np.isfinite(x).all()),monotonic=bool(np.all(delta>0)),gap_max_s=float(max(delta)),step_max_m=float(np.linalg.norm(np.diff(x[:,1:4],axis=0),axis=1).max()))
 metrics={k:stats(x) for k,x in tracks.items()}
 # Measure residual displacement against paired LIO on identical epochs, after one fixed yaw/SE3 fit. Report rather than tune.
 continuity={}
 for k in ('local','global'):
  x=tracks[k]
  if not len(x):continue
  lp,ok=interp(a,x[:,0]);xx=x[ok]
  if len(xx)<10:continue
  r,b=align(lp[ok],xx[:,1:4]);delta=np.diff(xx[:,1:4],axis=0)-np.diff(lp[ok]@r+b,axis=0)
  valid=np.diff(xx[:,0])<=.2;norm=np.linalg.norm(delta[valid],axis=1)
  continuity[k]=dict(pairs=int(len(norm)),max_m=float(max(norm)),p95_m=float(np.quantile(norm,.95)),p99_m=float(np.quantile(norm,.99)),rotation_fit='full_overlap_only_diagnostic_not_absolute_truth')
 positive=scene=='campus' and arm!='no_gnss'
 tail=[t for t in expected[LIO] if t+80_000_000>expected[IMU][-1]]
 gt=[t for t in expected.get(GNSS,[]) if t+80_000_000>expected[IMU][-1]]
 checks=dict(exact_callbacks=all(x['exact'] for x in callbacks.values()),immutable=q==req['tape']==json.loads((out/'input-after.json').read_text()),execution=ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive'],paused_start=gate['ready'] and gate['resumed'] and gate['stable_seconds']>=4 and gate['pre_resume_trace_empty'],
  policy=p['profile']=='standalone_1hz' and p['quality_mode']=='off' and p['motion_heading_policy']==('covariance_weighted_v1' if arm=='weighted' else 'unweighted_legacy') and p['standalone_time_only_continuity'] and not p['formal_admission'] and pol['factor_delay_s']==.08,
  strict_actual_association=not errors and raw==buf and counts['LioAbsolute']==s['lio_submitted'] and counts['GNSS_standalone']==s['gnss_submitted'],
  local_coverage=s['lio_submitted']>=.95*len(expected[LIO]) and metrics['local']['span']>=CASES[scene]['duration_s']-20 and metrics['local'].get('gap_max_s',float('inf'))<1,
  finite_monotonic=all(x['finite'] and x['monotonic'] for x in metrics.values()),
  expected_lock=(s['heading_locked'] and s['gnss_submitted']>=500 and metrics['global']['span']>=900) if positive else (not s['heading_locked'] and s['gnss_submitted']==s['global_samples']==0),
  gnss_accounting=s['gnss_seen']==len(expected.get(GNSS,[]))==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and s['gnss_queue_drop']==s['gnss_nonmonotonic']==0,
  covariance_admission=s['gnss_rejected']==(0 if arm=='no_gnss' else lock['standalone_invalid']),
  explicit_tail=s['lio_pending_at_shutdown']==len(tail) and s['gnss_pending_at_shutdown']<=len(gt))
 # Reference is only read by the privileged evaluator after estimator shutdown.
 with reference.open() as f:ref=np.asarray([[float(x[k]) for k in ('timestamp','x','y','z')] for x in csv.DictReader(f)])
 assert np.isfinite(ref).all() and np.all(np.diff(ref[:,0])>0)
 def eval_tracks(names):
  tt=ref[:,0];mask=np.ones(len(tt),bool);pos={}
  for k in names:pos[k],ok=interp(tracks[k],tt);mask&=ok
  if mask.sum()<100:return dict(samples=int(mask.sum()),qualified=False)
  y=ref[mask,1:];t=tt[mask];m={}
  def err(z):
   e=z-y;return dict(rmse=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),horizontal=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical=float(np.sqrt(np.mean(e[:,2]**2))))
  for k in names:
   x=pos[k][mask];r,b=align(x,y);early=t<=t[0]+30;r0,b0=align(x[early],y[early]);m[k]=dict(se3=err(x@r+b),first_30s=err(x@r0+b0))
  return dict(samples=int(mask.sum()),span_s=float(np.ptp(t)),metrics=m)
 refdiag=dict(full_local=eval_tracks(['lio','local']),common_global=eval_tracks(list(tracks)) if len(tracks['global']) else None,independent_truth=False,pose_frame_verified=False,absolute_geographic=False)
 report=dict(stage='P2-D2',scene=scene,arm=arm,passed=all(checks.values()),checks=checks,callbacks=callbacks,input=req,summary=s,extended_policy=p,factor_counts=dict(counts),factor_max_abs_s=maxdt,association_errors=len(errors),first_errors=errors[:10],actual_raw_equal=raw==buf,tail_lio_epochs=tail,tail_gnss_epochs=gt,trajectory=metrics,motion_compensated_continuity=continuity,reference_diagnostic=refdiag,formal_admission=False,lever_verified=False,reference_used_by_estimator=False,promotion=False)
 write(out/'report.json',report);print(json.dumps(report,indent=2),flush=True);assert report['passed'],checks
if __name__=='__main__':
 a=sys.argv[1]
 if a=='seal':seal(Path(sys.argv[2]),sys.argv[3],Path(sys.argv[4]))
 elif a=='prepare':prepare(Path(sys.argv[2]),Path(sys.argv[3]),sys.argv[4])
 elif a=='replay':replay(Path(sys.argv[2]),Path(sys.argv[3]))
 elif a=='audit':audit(*map(Path,sys.argv[2:5]))
 else:raise ValueError(a)
