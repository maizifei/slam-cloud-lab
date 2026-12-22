"""Compare full, dynamic-light and resident physical light on same runner and identical eligible scans."""
import argparse,csv,pathlib
import numpy as np
from p09b_eval import load_mode,pair,screen
from p08_prepare import read,require,write
def run(root):
    repeats={}
    for repeat in ('forward','reverse'):
        data={k:load_mode(root/repeat/k,'full' if k=='full' else 'light') for k in ('full','dynamic','static')}
        full,fs,fn=data['full'];dynamic,ds,dn=data['dynamic'];static,ss,sn=data['static']
        require(not full['static_light_target'] and not dynamic['static_light_target'] and static['static_light_target'],'actual target modes')
        require(set(fn)==set(fs) and set(dn)==set(sn) and set(dn)<=set(fn),'identical causal eligible scans')
        require(dynamic['physical_points']==static['physical_points']==272031 and static['native_target_rebuilds']==1 and all(int(v['target_raw_points'])==272031 for v in sn.values()),'one static physical light target')
        for k in fs:
            for field in ('source_ns','seed_ns','release_ns','map_seed','scan','scan_sha256','quality_phase','latest_fixed_delivery_ns','center_tile'):
                require(fs[k][field]==ds[k][field]==ss[k][field],'same source/seed '+field)
            require(ds[k]['reason']==ss[k]['reason'] and ds[k]['center_covered']==ss[k]['center_covered'],'unchanged light activation')
            require(set(ds[k]['selected_tiles'])<=set(ss[k]['selected_tiles']),'static light contains all active tiles')
        def metrics(rows,keys):
            rows=[rows[x] for x in keys];v=np.array([float(x['total_ms']) for x in rows]);return dict(n=len(rows),mean_ms=float(v.mean()),p95_ms=float(np.percentile(v,95)),sum_ms=float(v.sum()),load_sum_ms=sum(float(x['load_ms']) for x in rows),fit_sum_ms=sum(float(x['fit_ms']) for x in rows),rebuilds=sum(int(x['rebuilt']) for x in rows))
        eligible=sorted(dn);a=pair(fn,sn,eligible);b=pair(dn,sn,eligible)
        repeats[repeat]=dict(static_vs_full=a,static_vs_dynamic=b,static_geometry_screen_pass=screen(a) and screen(b),modes={k:dict(all_attempts=metrics(n,sorted(n)),common_eligible=metrics(n,eligible)) for k,(_,_,n) in data.items()})
    q=dict(experiment_id='V2-P1-09-B2-R-STATIC-LIGHT',repeats=repeats,comparison_qualified=True,geometry_screens_pass=all(r['static_geometry_screen_pass'] for r in repeats.values()),same_runner=True,counterbalanced=True,frozen_seed_only=True,production_feedback=False,hard_realtime_qualified=False,promotion=False)
    write(root/'static-light-comparison.json',q)
    print('Static light geometry screens',q['geometry_screens_pass'],flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=pathlib.Path,required=True);run(p.parse_args().root)
