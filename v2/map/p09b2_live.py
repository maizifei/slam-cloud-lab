"""Forward native matcher driven by this graph's previously published source-time ENU state.
Logical data-time delivery charges each measured worker roundtrip; replay can catch up, not a hard realtime claim.
"""
import bisect,csv,json,math,pathlib,subprocess,time
import numpy as np
from p08_prepare import mat,posevec,read,require,sha,write
from p09b_prepare import spec as spatial_spec,key,tile_id,nearby
from p09b_runtime import QualityGate,manifest
from p09b2_prepare import spec
class LiveMatcher:
    def __init__(self,mode,query,root,exe,out,ticks):
        self.mode=mode;self.query=query;self.root=root;self.out=out;self.ticks=ticks;self.cfg=spatial_spec()
        self.m=manifest(root,mode);self.meta=read(root/'georef.json');require(self.meta==read(query/'georef.json'),'map/query georef identity')
        self.T=np.linalg.inv(mat(self.meta['enu_map']));self.gate=QualityGate(self.cfg)
        q=read(query/'jobs.json');require(not q['query_truth_read'] and not q['precomputed_seeds_included'],'no external seed')
        self.jobs=q['jobs'];require(len(self.jobs)==566 and all(set(x)=={'source_ns','release_ns','scan','scan_sha256'} for x in self.jobs),'source-only jobs')
        self.i=0;self.pending=None;self.last_tiles=None;self.rows=[];self.delivered=[]
        self.err=(out/'matcher.stderr.log').open('w');self.proc=subprocess.Popen([str(exe.resolve())],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.err,text=True,bufsize=1)
        header=self.proc.stdout.readline();require(header.startswith('source_ns,accepted,reason,'),'worker protocol');self.fields=next(csv.reader([header]));self.raw=(out/'matcher-native.csv').open('w');self.raw.write(header)
    def ingest(self,e):self.gate.ingest(e)
    def due(self,n):
        if self.pending is None:return None
        if n<int(self.pending['delivery_ns']):return None
        e=self.pending;self.pending=None;require(n==int(e['delivery_ns']),'exact scheduled live map delivery');self.delivered.append([e['source_ns'],str(n)]);return e
    def release(self,n,output,wait):
        if self.i==len(self.jobs) or int(self.jobs[self.i]['release_ns'])>n:return
        j=self.jobs[self.i];self.i+=1;src=int(j['source_ns']);require(int(j['release_ns'])==n and self.pending is None,'source release, bounded one in-flight')
        k=bisect.bisect_right(self.ticks,src)-1;ts=self.ticks[k];require(0<=src-ts<=self.cfg['seed_max_age_ns'],'source IMU tick')
        wait(lambda:ts in output,'live source-time ENU state')
        state=output[ts];seed=posevec(self.T@mat(state));center=tile_id(seed,self.cfg['tile_size_m']);centerkey=key(*center)
        phase=self.gate.state(n);require(self.gate.last<n,'strict fixed-arrival causality')
        if self.mode=='full':selected=['map'];covered=True
        else:selected=sorted(key(*x) for x in nearby(center,self.cfg['active_halo_tiles']) if key(*x) in self.m['files']);covered=centerkey in self.m['files']
        points=sum(self.m['files'][x]['count'] for x in selected)
        row=dict(j,seed_ns=str(ts),seed_enu=state,map_seed=seed,quality_phase=phase,latest_fixed_delivery_ns=str(self.gate.last),center_tile=centerkey,center_covered=covered,selected_tiles=selected,target_raw_points=points,prior_delivered_map_count=len(self.delivered),dispatch_reason='attempt')
        if self.mode=='light' and phase=='fixed_good':row['dispatch_reason']='gnss_good'
        elif self.mode=='light' and not covered:row['dispatch_reason']='outside_retained_coverage'
        elif points<self.cfg['map_min_target_points']:row['dispatch_reason']='insufficient_target'
        self.rows.append(row)
        if row['dispatch_reason']!='attempt':return
        scan=self.query/'scans'/j['scan'];require(sha(scan.read_bytes())==j['scan_sha256'],'actual released cloud')
        paths=[str((self.root/self.m['files'][x]['file']).resolve()) for x in selected]
        line=' '.join([j['source_ns'],str(scan.resolve()),*map(str,seed),str(len(paths)),*paths])+'\n'
        start=time.monotonic_ns();self.proc.stdin.write(line);self.proc.stdin.flush();raw=self.proc.stdout.readline();elapsed=max(1,time.monotonic_ns()-start)
        require(raw and self.proc.poll() is None,'native matcher exited');vals=next(csv.reader([raw]));require(len(vals)==len(self.fields),'native columns');r=dict(zip(self.fields,vals))
        require(r['source_ns']==j['source_ns'] and int(r['target_raw_points'])==points and int(r['rebuilt'])==int(selected!=self.last_tiles),'native source/target/switch')
        self.last_tiles=selected;self.raw.write(raw);self.raw.flush()
        finite=('fit_ms','total_ms','load_ms','overlap','rmse_m','shift_m','angle_deg','plane_ratio','x','y','z','qx','qy','qz','qw')
        require(all(math.isfinite(float(r[x])) for x in finite) and int(r['accepted']) in (0,1),'native numeric output')
        row['native']=r;row['worker_roundtrip_ns']=elapsed
        if not int(r['accepted']):row['dispatch_reason']='geometry_rejected';return
        require(r['reason']=='accepted' and float(r['overlap'])>=.45 and 0<=float(r['rmse_m'])<=.30 and float(r['shift_m'])<=2 and float(r['angle_deg'])<=15 and int(r['plane_count'])>=100 and float(r['plane_ratio'])>=.001,'native geometry criteria')
        k=bisect.bisect_left(self.ticks,n+elapsed)
        if k==len(self.ticks) or self.ticks[k]-src>spec()['max_source_age_ns']:
            row['dispatch_reason']='latency_rejected';return
        row['delivery_ns']=str(self.ticks[k]);row['dispatch_reason']='map_factor'
        self.pending=row
    def finish(self):
        require(self.i==len(self.jobs) and self.pending is None and len(self.rows)==len(self.jobs),'all live source jobs accounted')
        self.proc.stdin.close();require(self.proc.wait(timeout=20)==0,'native matcher exit')
        self.raw.close();self.err.close()
        write(self.out/'live-receipt.json',dict(mode=self.mode,rows=self.rows,delivered=self.delivered,query_truth_read=False,source_time_native_state=True,measured_worker_delay=True,precomputed_seeds_used=False,promotion=False))
    def close(self):
        if self.proc.poll() is None:self.proc.terminate();self.proc.wait(timeout=10)
        self.raw.close();self.err.close()
