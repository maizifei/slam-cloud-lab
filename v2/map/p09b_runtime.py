"""Forward-only spatial scheduling and fresh native registration. Separate quality / coverage / geometry decisions."""
import argparse,collections,csv,json,math,pathlib,subprocess,time
import numpy as np
from c0b3c2_prepare import sha,require,write
from p09b_prepare import spec,read,key,tile_id,nearby
class QualityGate:
    def __init__(self,cfg):
        self.c=cfg;self.last=0;self.active=False;self.streak=0;self.confirmed=0;self.started=False
    def ingest(self,e):
        n=int(e['delivery_ns']);require(e['status']==4 and n>self.last,'arrival order');gap=n-self.last if self.last else 0
        if self.last and gap>self.c['fixed_timeout_ns']:self.active=True;self.streak=0;self.confirmed=0
        if self.active:
            if not self.confirmed and gap>self.c['confirmation_max_gap_ns']:self.streak=0
            self.streak+=1
            if not self.confirmed and self.streak>=self.c['recovery_confirmation_count']:self.confirmed=n
        self.started=True;self.last=n
    def state(self,n):
        if not self.started or n-self.last>self.c['fixed_timeout_ns']:
            self.active=True;self.streak=0;self.confirmed=0;return 'degraded'
        if self.active and self.confirmed and n-self.confirmed>=self.c['post_confirm_map_hold_ns']:
            self.active=False;self.confirmed=0;self.streak=0
        if not self.active:return 'fixed_good'
        return 'recovery_hold' if self.confirmed else 'reacquiring'
def manifest(root,mode):
    m=read(root/'manifest.json');require(m['mode']==mode and not m['query_data_used_for_retention'],'map membership identity')
    require(set(p.name for p in root.glob('*.pcd'))=={e['file'] for e in m['files'].values()},'physically separate PCD inventory')
    for e in m['files'].values():require(sha((root/e['file']).read_bytes())==e['sha256'],'tile integrity '+e['file'])
    require(sum(e['count'] for e in m['files'].values())==m['point_count'],'tile point accounting')
    return m
def schedule(query,root,mode,static_light=False):
    require(not static_light or mode=="light","static target only for physical light map")
    r=spec();m=manifest(root,mode);q=read(query/'jobs.json');g=read(query/'fixed-arrivals.json');require(not q['query_truth_read'],'truth isolation')
    gate=QualityGate(r);i=0;rows=[];last=0
    for j in q['jobs']:
        n=int(j['source_ns']);tick=int(j['release_ns']);require(n>last and int(j['seed_ns'])<=n<tick and 0<=n-int(j['seed_ns'])<=r['seed_max_age_ns'],'causal query seed and release');last=n
        # Incremental receiver arrival processing: no use of future fixed rows or query truth.
        while i<len(g['rows']) and int(g['rows'][i]['delivery_ns'])<tick:
            gate.ingest(g['rows'][i]);i+=1
        phase=gate.state(tick);center=tile_id(j['map_seed'],r['tile_size_m']);centerkey=key(*center)
        if mode=='full':selected=['map'];coverage=True
        else:
            selected=sorted(m['files']) if static_light else sorted(key(*x) for x in nearby(center,r['active_halo_tiles']) if key(*x) in m['files'])
            coverage=centerkey in m['files']
        points=sum(m['files'][x]['count'] for x in selected)
        reason='attempt'
        if mode=='light' and phase=='fixed_good':reason='gnss_good'
        elif mode=='light' and not coverage:reason='outside_retained_coverage'
        elif points<r['map_min_target_points']:reason='insufficient_target'
        rows.append(dict(j,quality_phase=phase,latest_fixed_delivery_ns=str(gate.last),center_tile=centerkey,center_covered=coverage,selected_tiles=selected,target_raw_points=points,reason=reason))
    return m,rows
def run(a):
    static_light=getattr(a,"static_light_target",False);m,rows=schedule(a.query,a.map,a.mode,static_light);a.out.mkdir(parents=True,exist_ok=True)
    write(a.out/'schedule.json',dict(mode=a.mode,rows=rows,query_truth_read=False,static_light_target=static_light,policy='causal fixed-arrival timeout/confirmation, current map-seed tile, no query mask; replay not feedback'))
    counts=collections.Counter(x['reason'] for x in rows)
    if a.plan_only:return dict(mode=a.mode,counts=dict(counts),quality=dict(collections.Counter(x['quality_phase'] for x in rows)),covered=sum(x['center_covered'] for x in rows),mean_selected_target_points=float(np.mean([x['target_raw_points'] for x in rows if x['reason']=='attempt'])),total_points=m['point_count'])
    require(a.exe is not None,'native matcher required')
    with (a.out/'worker.stderr.log').open('w') as err,(a.out/'native.csv').open('w') as log:
        proc=subprocess.Popen([str(a.exe.resolve())],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1)
        try:
            header=proc.stdout.readline();require(header.startswith('source_ns,accepted,reason,'),'native worker header');log.write(header)
            h=next(csv.reader([header]));native=[];last_tiles=None
            for j in rows:
                if j['reason']!='attempt':continue
                scan=a.query/'scans'/j['scan'];require(sha(scan.read_bytes())==j['scan_sha256'],'actual released scan')
                paths=[str((a.map/m['files'][i]['file']).resolve()) for i in j['selected_tiles']]
                line=' '.join([j['source_ns'],str(scan.resolve()),*map(str,j['map_seed']),str(len(paths)),*paths])+'\n'
                begin=time.monotonic_ns();proc.stdin.write(line);proc.stdin.flush();out=proc.stdout.readline();wall_ms=(time.monotonic_ns()-begin)*1e-6
                require(out and proc.poll() is None,'native worker exited');r0=dict(zip(h,next(csv.reader([out]))));require(len(r0)==len(h) and r0['source_ns']==j['source_ns'] and int(r0['target_raw_points'])==j['target_raw_points'],'native packet and target cardinality')
                require(int(r0['rebuilt'])==int(j['selected_tiles']!=last_tiles),'actual active target switch');last_tiles=j['selected_tiles']
                require(int(r0['accepted']) in (0,1) and (r0['reason']=='accepted')==bool(int(r0['accepted'])),'native geometry gate')
                require(all(math.isfinite(float(r0[x])) for x in ('fit_ms','total_ms','load_ms','overlap','rmse_m','shift_m','angle_deg','plane_ratio','x','y','z','qx','qy','qz','qw')),'native finite')
                log.write(out);log.flush();native.append(dict(**r0,host_roundtrip_ms=wall_ms))
            proc.stdin.close();require(proc.wait(timeout=20)==0,'native worker exit')
        finally:
            if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
    require(len(native)==counts['attempt'],'attempt count')
    def q(v):
        x=np.array(v,dtype=float);return dict(mean=float(x.mean()),p95=float(np.percentile(x,95)),max=float(x.max()))
    result=dict(mode=a.mode,static_light_target=static_light,source_count=len(rows),attempts=len(native),accepted=sum(int(x['accepted']) for x in native),schedule_counts=dict(counts),quality=dict(collections.Counter(x['quality_phase'] for x in rows)),center_covered=sum(x['center_covered'] for x in rows),physical_pcd_count=len(m['files']),physical_points=m['point_count'],physical_pcd_bytes=sum(x['bytes'] for x in m['files'].values()),target_points=q([x['target_points'] for x in native]),target_raw_points=q([x['target_raw_points'] for x in native]),native_target_rebuilds=sum(int(x['rebuilt']) for x in native),fit_ms=q([x['fit_ms'] for x in native]),total_ms=q([x['total_ms'] for x in native]),load_ms=q([x['load_ms'] for x in native]),host_roundtrip_ms=q([x['host_roundtrip_ms'] for x in native]),native_attempts_validated=True,fresh_registration=True,native_HF_feedback=False,real_time_paced=False,query_truth_read=False,promotion=False)
    write(a.out/'qualification.json',result);print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--query',type=pathlib.Path,required=True);p.add_argument('--map',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--exe',type=pathlib.Path);p.add_argument('--mode',choices=['full','tiled','light'],required=True);p.add_argument('--plan-only',action='store_true');p.add_argument('--static-light-target',action='store_true');a=p.parse_args();v=run(a);print(json.dumps(v)) if a.plan_only else None
