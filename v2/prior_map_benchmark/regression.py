"""D01 cohort masks from the locked Map-0 contract, and post-match latency stress.
No stale observation is re-stamped. This analysis never calls HF or uses its graph buffers.
"""
from score import rows,read,write,rms,verify,digest,LOCK,MODES,Path,json,sys,HERE,np
from decimal import Decimal
from statistics import median
def run(raw,native,results):
    cfg=read(HERE.parent/'unified_fusion/map0/benchmark-contract.json')
    assert digest(raw/'p09.json')==LOCK['files']['p09.json']['sha256']
    assert digest(raw/'control.csv')==LOCK['files']['control.csv']['sha256']
    original=read(raw/'p09.json')
    assert not original['query_truth_fit']
    c=cfg['construction'];controls=rows(raw/'control.csv')
    phases={v['point_id']:v['phase'] for v in original['controls']}
    assert len(phases)==len(controls)==c['all_controls']==16
    assert abs(original['source_fixed_gap_s']-c['outage_fixed_gap_s'])<1e-6
    assert {v['point_id']:int(v['stamp_ns']) for v in original['controls']}=={r['point_id']:int(Decimal(r['timestamp'])*10**9) for r in controls}
    masks=dict(all=list(phases),outage=[k for k,p in phases.items() if p=='outage'],regression=c['regression_control_ids'])
    assert len(masks['outage'])==13 and len(masks['regression'])==4 and set(masks['regression'])<=set(masks['outage'])
    data=rows(results/'arrival_controls.csv')
    cohorts=[]
    for m in ['initial_LIO']+MODES:
        group=[x for x in data if x['mode']==('K0' if m=='initial_LIO' else m)]
        col='lio' if m=='initial_LIO' else 'available'
        for key,ids in masks.items():
            ds=[x for x in group if x['point'] in ids and x['rep']=='1']
            assert len(ds)==len(ids)
            xy=[float(x[col+'_xy_cm']) for x in ds]
            z=[float(x[col+'_z_cm']) for x in ds]
            assert all(len(set(x['used_source_ns'] for x in group if x['point']==p))==1 for p in ids)
            cohorts.append(dict(mode=m,cohort=key,n=len(ds),xy_rmse_cm=rms(xy),z_rmse_cm=rms(z),pos_rmse_cm=rms(np.hypot(xy,z)),
                max_xy_cm=max(xy),better_xy_than_lio=sum(float(x[col+'_xy_cm'])<float(x['lio_xy_cm']) for x in ds)))
    write(results/'cohorts.csv',cohorts)
    verify(raw/'query',LOCK['inputs']['query'])
    release={int(x['source_ns']):int(x['release_ns']) for x in read(raw/'query/jobs.json')['jobs']}
    stats=[]
    for m in MODES:
        for rep in (1,2,3):
            path=native/f'rep{rep}'
            meta=read(path/'receipt.json')
            assert digest(path/(m+'.csv'))==next(x['csv_sha256'] for x in meta['methods'] if x['mode']==m)
            ms=rows(path/(m+'.csv'))
            assert list(release)==[int(x['ns']) for x in ms]
            finish=0;age=[];times=[]
            for x in ms:
                ns=int(x['ns'])
                finish=max(finish,release[ns])+round(float(x['wall_ms'])*1e6)
                if int(x['accepted']):
                    age.append((finish-ns)/1e6);times.append(ns)
            for delay in [0,50,100,200,250,400,2200]:
                a=np.asarray(age)+delay
                kept=np.array(times)[a<=250]
                stats.append(dict(mode=m,rep=rep,post_match_delay_ms=delay,limit_ms=250,geometry_accepted=len(times),
                    fresh_geometry_accepted=len(kept),expired=len(times)-len(kept),of_total_566=len(kept)/566,
                    max_source_gap_s=float(np.diff(kept).max()/1e9) if len(kept)>1 else '',
                    p95_accepted_age_ms=float(np.percentile(a,95))))
    write(results/'latency.csv',stats)
    print('D01 cohort counts',masks,'latency rows',len(stats))
if __name__=='__main__':run(*map(Path,sys.argv[1:4]))
