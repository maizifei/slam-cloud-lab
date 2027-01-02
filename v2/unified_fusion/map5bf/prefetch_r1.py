"""Real tile builds / matcher solve with bounded LRU and a past-only one-step prefetch.
One worker; charge speculative build to modeled source-record FIFO. No online certification.
"""
import collections,math,sys,time,tempfile,sqlite3,resource
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
from receipts import lock
sys.path.insert(0,str(U/'map5am'));import mag_motion as mm
m=mm.m
from receipts import R
class Cache(m.Tiles):
 def __init__(self,p,tmp):
  super().__init__(p,tmp);self.cache=collections.OrderedDict();self.hits=0;self.misses=0;self.build_s=[]
 def get(self,T):
  k=tuple(np.floor(T[:2,3]/40).astype(int).tolist())
  if k in self.cache:
   self.hits+=1;self.cache.move_to_end(k);return self.cache[k]
  self.misses+=1;start=time.perf_counter();model=super().get(T);self.build_s.append(time.perf_counter()-start)
  if model is not None:
   self.cache[k]=model
   while len(self.cache)>4:self.cache.popitem(last=False)
  return model
 def warm(self,T):
  k=tuple(np.floor(T[:2,3]/40).astype(int).tolist());
  if k in self.cache:return 0.,False
  start=time.perf_counter();self.get(T);return time.perf_counter()-start,True
def stats(v):
 return dict(n=len(v),median=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v))) if v else dict(n=0)
def run(scene,seq,mp,source,prior,timing,out):
 out.mkdir(parents=True,exist_ok=True)
 for n,p in [('map5FR1-MAG4D-'+scene+'-source-map',mp),('map5AJ-MAG4D-'+seq+'-native-LIO',source),('map5AN-MAG4D-'+seq+'-motion-match',prior)]:lock(n,p)
 lock('map5AZ-MAG4D-'+seq+'-latency',timing);az=R.read(timing/'report.json');az_rows={x['index']:x for x in R.read(timing/'rows.json')};native=source/'native';a=R.read(native/'report.json');b=R.read(mp/'report.json');q=R.read(prior/'report.json');anchor=q['anchor'];assert q['stage']=='completed' and q['after_anchor_reference_not_used_for_seeds'] and not q['promotion']
 src=mp/b['map']['fine']['path'];assert R.sha(src)==q['source_map_sha256']==b['map']['fine']['sha256'] and a['lio_sha256']==q['native_lio_sha256']==R.sha(native/'lio-ns.txt')
 E=np.array(a['calibration']['T_imu_lidar']).reshape(4,4);t,v=mm.load_lio(native/'lio-ns.txt');roster=R.read(native/'scan-roster.json');headers=[int(x) for x in (native/'r2r2-trace/published_lidar_ns.txt').read_text().splitlines()];by=mm.indexed(headers,t,0,110_000_000)
 db=native/'measurements.sqlite3';assert R.sha(db)==a['measurement_cdr_tape_sha256']
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as d:actual=list(d.execute("SELECT header_ns,record_ns FROM measurements WHERE topic='/lio/odom' ORDER BY id"))
 assert [z[0] for z in actual]==t.tolist();seen=dict(actual);old=R.read(prior/'rows.json');assert len(old)==len(roster)
 rows=[];last=None;B=None;prev_position=None;prev_state=None;init=int(anchor['i'])
 with tempfile.TemporaryDirectory(prefix='map5az-latency-') as td:
  start=time.perf_counter();tiles=Cache(src,Path(td));preload=time.perf_counter()-start
  for i,r in enumerate(roster):
   if i<init:continue
   start=time.perf_counter();cloud,O,assoc=mm.motion(r,native/'scans'/r['file'],t,v,E,by,seen)
   prep=time.perf_counter()-start
   if cloud is None:
    rows.append(dict(index=i,reason=assoc['reason'],prep_s=prep));continue
   ready=int(assoc['ready_record_ns']);state=int(assoc['state_ns']);assert assoc==old[i]['association']
   if i==init:
    assert state==anchor['state_ns'];B=np.array(anchor['T_map_imu'])@np.linalg.inv(O);last=ready
    rows.append(dict(index=i,reason='locked_AN_diagnostic_anchor',prep_s=prep));continue
   assert B is not None and last is not None
   seed=B@O;k=tuple(np.floor(seed[:2,3]/40).astype(int).tolist());cache_hit=k in tiles.cache
   z,X=m.trial(tiles,cloud,seed);elapsed=time.perf_counter()-start
   begin=max(ready,last);finish=begin+math.ceil(elapsed*1e9);last=finish
   # The map matcher has its own local prior; it may correct it even if
   # its result is too late for HF's historical state association window.
   if X is not None:B=X@np.linalg.inv(O)
   lag=(finish-state)*1e-9
   # Forecast a pose 5 s ahead from only previous and current solved/propagated pose.
   # Any speculative build occupies the same worker until completion.
   P=B@O;warm=0.;did_warm=False
   if prev_position is not None and 0<state-prev_state<=15*10**9:
    vpos=(P[:3,3]-prev_position)*(5e9/(state-prev_state));norm=np.linalg.norm(vpos)
    if norm>0: vpos*=min(1.,12./norm)
    future=P.copy();future[:3,3]+=vpos
    if tuple(np.floor(future[:2,3]/40).astype(int).tolist())!=k:
     warm,did_warm=tiles.warm(future);last=finish+math.ceil(warm*1e9)
   prev_position=P[:3,3].copy();prev_state=state
   before=az_rows[i];same=bool(before.get('accepted'))==bool(z['accepted'])
   if X is not None and before.get('accepted'):same=bool(same and np.max(abs(np.array(before['T_map_imu'])-X))<1e-7)
   rows.append(dict(index=i,reason=z['reason'],accepted=bool(z['accepted']),state_ns=state,ready_ns=ready,virtual_start_ns=begin,virtual_finish_ns=finish,ready_lag_s=(ready-state)*1e-9,prep_s=prep,wall_total_s=elapsed,queue_s=(begin-ready)*1e-9,ready_plus_compute_lag_s=lag,within_record_deadline_430ms=bool(z['accepted'] and lag<=.430),within_record_deadline_800ms=bool(z['accepted'] and lag<=.800),within_record_deadline_1500ms=bool(z['accepted'] and lag<=1.500),previous_AN_pass=bool(old[i].get('feedback',{}).get('accepted')),T_map_imu=X.tolist() if X is not None else None,cache_hit=cache_hit,prefetch_build_s=warm,prefetch_attempted=did_warm,exact_previous_geometry=bool(same)))
   if i%30==0:print(i,'attempts',len(rows),flush=True)
 valid=[z for z in rows if 'accepted' in z];yes=[z for z in valid if z['accepted']];assert len(valid)>100 and yes
 assert all(z['exact_previous_geometry'] for z in valid), 'cache must not change geometric matches'
 rep=dict(stage='completed',sequence=seq,init_anchor_index=init,attempts=len(valid),geometric_accepts=len(yes),old_AN_geometric_accepts=sum(z['previous_AN_pass'] for z in valid),preload_wall_s=preload,wall_total_s=stats([z['wall_total_s'] for z in valid]),deskew_load_wall_s=stats([z['prep_s'] for z in valid]),source_ready_lag_s=stats([z['ready_lag_s'] for z in valid]),virtual_fifo_queue_s=stats([z['queue_s'] for z in valid]),ready_plus_compute_lag_s=stats([z['ready_plus_compute_lag_s'] for z in yes]),accepted_under_deadlines={str(s):sum(z[k] for z in yes) for s,k in [(430,'within_record_deadline_430ms'),(800,'within_record_deadline_800ms'),(1500,'within_record_deadline_1500ms')]},fixed_AN_initial_anchor_reference_assisted=True,reference_read_during_test=False,single_worker_actual_compute=True,source_record_fifo_timing_model=True,cache_capacity=4,cache_hits=tiles.hits,cache_misses=tiles.misses,actual_tile_build_s=stats(tiles.build_s),prefetch_builds=sum(z['prefetch_attempted'] for z in valid),charged_prefetch_total_s=sum(z['prefetch_build_s'] for z in valid),query_cache_hits=sum(z['cache_hit'] for z in valid),peak_RSS_MiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,prior_AZ=az,exact_previous_geometry=True,actual_HF_factors=0,online_runtime_certified=False,formal_accuracy=False,promotion=False)
 R.write(out/'rows.json',rows);R.write(out/'report.json',rep);print(rep,flush=True)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
