"""Independent reconciliation of live matcher source state, selected map tiles, timing and native received poses."""
import bisect,collections,csv,pathlib
import numpy as np
from p08_prepare import read,mat,posevec,require,sha
from p09b_prepare import spec as spatial_spec,key,nearby,tile_id
from p09b_runtime import QualityGate,manifest
from p09b2_prepare import spec
def verify(base,mp,query,d,arm,states):
    if arm=='gnss':
        require(not (d/'live-receipt.json').exists() and not list(csv.DictReader((d/'map-input.csv').open())),'no map input')
        return [],dict(attempts=0,delivered=0)
    r=read(d/'live-receipt.json');m=manifest(mp,arm);meta=read(mp/'georef.json');q=read(query/'jobs.json');cfg=spatial_spec()
    require(r['source_time_native_state'] and r['measured_worker_delay'] and not r['precomputed_seeds_used'] and not r['query_truth_read'] and r['mode']==arm,'live provenance')
    require(len(r['rows'])==len(q['jobs'])==566,'source coverage');ticks=[int(l.split()[0]) for l in (base/'sensor/imu.txt').read_text().splitlines()];fix=read(base/'gnss-all.json')['rows'];gate=QualityGate(cfg);i=0;maps=[];T=np.linalg.inv(mat(meta['enu_map']))
    native=list(csv.DictReader((d/'matcher-native.csv').open()));j=0;last_tiles=None;latency=[];previous_deliveries=[];accepted=0
    for e,f in zip(r['rows'],q['jobs']):
        require(all(e[k]==v for k,v in f.items()),'native immutable source');src=int(e['source_ns']);rel=int(e['release_ns']);n=int(e['seed_ns']);sel=e['selected_tiles']
        require(n==ticks[bisect.bisect_right(ticks,src)-1] and n in states and np.array_equal(states[n],e['seed_enu']),'same-run actual source-time published state')
        require(np.allclose(mat(e['map_seed']),T@mat(states[n]),atol=1e-10,rtol=0),'live map-space seed')
        require(e['prior_delivered_map_count']==sum(v<=rel for v in previous_deliveries),'prior map feedback timeline')
        while i<len(fix) and int(fix[i]['delivery_ns'])<rel:gate.ingest(fix[i]);i+=1
        phase=gate.state(rel);center=tile_id(e['map_seed'],cfg['tile_size_m']);ck=key(*center)
        expected=['map'] if arm=='full' else sorted(key(*x) for x in nearby(center,cfg['active_halo_tiles']) if key(*x) in m['files'])
        covered=arm=='full' or ck in m['files'];pts=sum(m['files'][x]['count'] for x in expected)
        require(e['quality_phase']==phase and int(e['latest_fixed_delivery_ns'])==gate.last and e['center_tile']==ck and e['center_covered']==covered and sel==expected and e['target_raw_points']==pts,'causal map policy')
        skip='gnss_good' if arm=='light' and phase=='fixed_good' else 'outside_retained_coverage' if arm=='light' and not covered else 'insufficient_target' if pts<cfg['map_min_target_points'] else None
        if skip:require(e['dispatch_reason']==skip and 'native' not in e,'skipped map worker');continue
        v=e['native'];require(v==native[j] and int(v['rebuilt'])==int(sel!=last_tiles) and int(v['target_raw_points'])==pts,'fresh native row identity')
        j+=1;last_tiles=sel;latency.append(e['worker_roundtrip_ns']*1e-6)
        if not int(v['accepted']):require(e['dispatch_reason']=='geometry_rejected','geometry rejection');continue
        accepted+=1;k=bisect.bisect_left(ticks,rel+e['worker_roundtrip_ns'])
        if k==len(ticks) or ticks[k]-src>spec()['max_source_age_ns']:
            require(e['dispatch_reason']=='latency_rejected','stale map rejection');continue
        require(e['dispatch_reason']=='map_factor' and int(e['delivery_ns'])==ticks[k] and ticks[k]>rel,'measured logical delivery')
        maps.append(e);previous_deliveries.append(ticks[k])
    require(j==len(native) and [[e['source_ns'],e['delivery_ns']] for e in maps]==r['delivered'] and len(maps)>0,'full fresh map dispatch')
    rows=list(csv.DictReader((d/'map-input.csv').open()));require(len(rows)==len(maps),'native received map values')
    for a,b in zip(rows,maps):
        v=b['native'];require(a['stamp_ns']==b['source_ns'] and np.allclose(mat([float(a[x]) for x in ('x','y','z','qx','qy','qz','qw')]),mat([float(v[x]) for x in ('x','y','z','qx','qy','qz','qw')]),atol=1e-10,rtol=0),'native map candidate exact')
    reasons=dict(collections.Counter(x['dispatch_reason'] for x in r['rows']))
    require(sum(x['prior_delivered_map_count']>0 for x in maps)>0,'subsequent feedback-conditioned matching')
    return maps,dict(attempts=j,geometry_accepted=accepted,delivered=len(maps),reasons=reasons,max_source_age_ms=max((int(x['delivery_ns'])-int(x['source_ns']))*1e-6 for x in maps),worker_ms_mean=float(np.mean(latency)),worker_ms_p95=float(np.percentile(latency,95)),source_state_witness=True,prior_factor_conditioned_attempts=sum(x['prior_delivered_map_count']>0 for x in r['rows'] if 'native' in x))
