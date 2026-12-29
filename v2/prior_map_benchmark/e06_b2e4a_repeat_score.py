"""E4-A FULL-only same-runner repeatability; strict evaluator and diagnostic resource scopes."""
import csv, hashlib, json, math, statistics, sys
from pathlib import Path
import numpy as np
from e06_b2d2c_audit import read, rows, sha
from e06_b2e3b_score import main as s1_score
from e06_b2e3b_native_score import main as native_score

LOCKS={"S1":["8b4c11a7f6422adfd0d620b7ac99d8bd3ad0efa9e463d9f8dc6d64bd9ebce280","86ed32bd93afff84452eb8b1c6f0efd525f5d4b00eb7c64ebbba4487c0a78bff"],"S4":["124636ca60d3c62fd5c3d4954c4326ee0f2ab6015f730b049b4fa5ebb5ea6c7d","c5d78ea739cdd56bd686714cfbea6b7817d745de691663ef4aca08374efdadb3"],"S5":["e45c1a6c517ac2114daa129377fa33cc8eaffde97bd83f24eb60d83eefe08bb4","f7d73d7557afcfc523364cc4be21d0a04d8fe44504ac04ed8e007cf483897c23"]}
EXPECTED=432
REPS=('1','2','3')
STAGE='E06-B2-E4-A'

def stats(values):
    assert len(values)==3 and all(math.isfinite(x) and x>=0 for x in values)
    lo,hi=min(values),max(values); med=statistics.median(values)
    return dict(min=lo,median=med,max=hi,relative_range=(hi-lo)/med if med else None)

def qualification(records):
    counts={k:stats([x['metrics'][k] for x in records]) for k in ('matched','correct','danger','missing')}
    flags=dict(all_driver_success=all(x['driver_returncode']==0 for x in records),
        all_native_complete=all(x['native_complete'] for x in records),
        all_coverage_at_least_95pct=all(x['metrics']['matched']>=411 for x in records),
        all_danger_at_most_1pct=all(x['metrics']['danger']<=4 for x in records),
        count_span_at_most_9_epochs=all(counts[k]['max']-counts[k]['min']<=9 for k in ('matched','correct','danger')))
    return dict(counts=counts,flags=flags,screen_pass=all(flags.values()))

def resource_fields(method,diag,epochpath):
    if method=='S1':
        lat=[float(x['send_to_output_ms']) for x in rows(epochpath) if x['profile']=='FULL' and x['class']!='missing']
        assert lat and all(math.isfinite(x) and x>=0 for x in lat)
        return dict(rss_hwm_kib=diag['rss_hwm_kib'],cpu_s=diag['cpu_ticks']/diag['clock_ticks_per_sec'],
            wall_s=diag['wall_s'],latency_p50_ms=float(np.percentile(lat,50)),latency_p95_ms=float(np.percentile(lat,95)),
            latency_p99_ms=float(np.percentile(lat,99)))
    return dict(rss_hwm_kib=diag['rss_hwm_kib'],cpu_s=diag['user_cpu_s']+diag['system_cpu_s'],wall_s=diag['wall_s'])

def main(method,ev,root,cov,base,out):
    assert method in LOCKS
    assert [sha(base/'result.json'),sha(base/'per-epoch.csv')]==LOCKS[method]
    baseline=read(base/'result.json');assert baseline['expected']==EXPECTED and baseline['method']==method
    assert (root/'host/cpu.txt').is_file(), 'same job host inventory missing'
    out.mkdir(parents=True,exist_ok=True)
    records=[];previous_end=0
    for repeat in REPS:
        p=root/repeat;dst=out/repeat
        # Only FULL is scored; do not substitute prior map profiles or change denominators.
        inp=out/('input-'+repeat);inp.mkdir(exist_ok=True)
        (inp/'FULL').symlink_to(p.resolve(),target_is_directory=True)
        if method=='S1':s1_score(ev,inp,cov,dst,profiles=('FULL',))
        else:native_score(method,ev,inp,cov,dst,profiles=('FULL',))
        r=read(dst/'result.json');assert r['profiles']==['FULL'] and r['expected']==EXPECTED and not r['formal_accuracy'] and not r['promotion'] and not r['rank_allowed']
        for key in ('fixed_input_lock','coverage_receipt_sha256','coverage_csv_sha256'):
            assert r[key]==baseline[key],(repeat,key,'input changed')
        if method=='S1':assert r['raw_input_lock']==baseline['raw_input_lock']
        else:assert r['native_map_lock_sha256']==baseline['native_map_lock_sha256']
        x=r['results']['FULL'];assert x['map_variant']==baseline['results']['FULL']['map_variant']
        m=x['metrics'];diag=x['diagnostics'];assert m['expected']==EXPECTED and m['correct']+m['danger']+m['intermediate']+m['missing']==EXPECTED
        rc=int((p/'driver-returncode.txt').read_text())
        begin=int((p/'driver-start-ns.txt').read_text());end=int((p/'driver-end-ns.txt').read_text())
        assert previous_end<begin<end,'repeat wall-clock windows overlap or are invalid'
        previous_end=end
        fields=resource_fields(method,diag,dst/'per-epoch.csv')
        assert all(math.isfinite(v) and v>=0 for v in fields.values()) and all(fields[k]>0 for k in ('rss_hwm_kib','cpu_s','wall_s'))
        records.append(dict(repeat=int(repeat),driver_start_unix_ns=begin,driver_end_unix_ns=end,driver_wall_s=(end-begin)/1e9,metrics=m,driver_returncode=rc,native_complete=diag.get('native_complete',True),
            native_returncode=diag.get('returncode'),resources=fields,score_sha256=sha(dst/'result.json'),epoch_sha256=sha(dst/'per-epoch.csv')))
        (inp/'FULL').unlink();inp.rmdir()
    resource_summary={k:stats([r['resources'][k] for r in records]) for k in records[0]['resources']}
    result=dict(stage=STAGE,dataset='D04',profile='FULL',method=method,expected=EXPECTED,repeat_count=len(records),
        replay_policy='three fresh process runs, same job/runner per method, uncontrolled page cache; no warmup excluded',
        resource_scope=('S1 1x: sampled native node RSS HWM/CPU and playback wall; send-to-output latency only matched outputs' if method=='S1' else
            'S4 offline native process GNU time user+sys/RSS/wall; conversion excluded' if method=='S4' else 'S5 offline native replay wall time; RUSAGE_CHILDREN CPU/HWM process-child scope, not equivalent to S4 or S1'),
        host_cpu_sha256=sha(root/'host/cpu.txt'),baseline_score_sha256=LOCKS[method][0],baseline_epoch_sha256=LOCKS[method][1],
        records=records,resource_summary=resource_summary,diagnostic_repeatability=qualification(records),
        formal_accuracy=False,promotion=False,rank_allowed=False,comparable_online_resources=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(method,result['diagnostic_repeatability']['flags'],resource_summary)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
