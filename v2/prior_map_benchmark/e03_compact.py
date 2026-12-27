"""Persist compact all-cell reports, per-epoch classification masks and resource tails."""
import csv,json,sys
from pathlib import Path
from collections import defaultdict
from statistics import median
import numpy as np
from e03_score import rows,write,n,f,sg,pg,ag,ad
from prepare import digest,read
def compact(scored,sweeps,fixtures,out,datasets):
    groups=defaultdict(list)
    paired=rows(scored/'paired.csv')
    out.mkdir(exist_ok=True,parents=True)
    for r in paired:groups[r['dataset'],r['mode'],r['phase'],r['case']].append(r)
    meta=[];masks=[];overall=[];cases=rows(scored/'cells.csv')
    for ds in datasets:
        lock=read(fixtures/ds/'fixture/lock.json')
        for phase in ['screen','reserve']:
            lst=[x for x in lock['frames'] if x['split']==phase]
            meta.append(dict(dataset=ds,phase=phase,ns=[x['ns'] for x in lst],ranks=[x['rank'] for x in lst],selected_from=lock['full_count']))
            for key,l in sorted(groups.items()):
                if key[0]!=ds or key[2]!=phase:continue
                idx={r['ns']:r for r in l}
                ordered=[idx[x['ns']] for x in lst]
                masks.append(dict(dataset=ds,mode=key[1],phase=phase,case=key[3],
                    flags=''.join(x['flag'] for x in ordered),
                    accepted=''.join(x['accepted'] for x in ordered),
                    solver_good=''.join(x['solver_good'] for x in ordered),
                    quality_good=''.join(x['quality_good'] for x in ordered),
                    prior=''.join(x['prior'] for x in ordered),
                    timely_correct=''.join(x['correct_250ms'] for x in ordered)))
        for mode in ('K1','K2','K3','K4','K5P','K5V'):
            folder=sweeps/ds/mode
            receipt=read(folder/'receipt.json')
            screen=[r for r in rows(folder/'screen.csv') if r['case']!='e02']
            assert len(screen)==720
            def pct(k):
                return [round(float(v),5) for v in np.percentile([f(r,k) for r in screen],[50,95,99])]
            wall=pct('wall_ms');cpu=pct('cpu_ms');fit=pct('fit_ms');gate=pct('gate_ms')
            overall.append(dict(dataset=ds,mode=mode,n=len(screen),accepted=sum(n(r,'accepted') for r in screen),
                correct_xyz=sum(ag(r) for r in screen),danger_xyz=sum(ad(r) for r in screen),solver_good_xyz=sum(sg(r) for r in screen),
                prior_only_good_xyz=sum(pg(r)*(1-n(r,'prior')) for r in screen),
                correct_xyz_under250ms=sum(ag(r) and f(r,'wall_ms')<=250 for r in screen),
                correct_xyz_over250ms=sum(ag(r) and f(r,'wall_ms')>250 for r in screen),
                over250ms=sum(f(r,'wall_ms')>250 for r in screen),wall_p50_ms=wall[0],wall_p95_ms=wall[1],wall_p99_ms=wall[2],
                cpu_p50_ms=cpu[0],cpu_p95_ms=cpu[1],cpu_p99_ms=cpu[2],fit_p95_ms=fit[1],gate_p95_ms=gate[1],
                coarse_attempts=sum(n(r,'coarse_attempt') for r in screen),coarse_ok=sum(n(r,'coarse_ok') for r in screen),
                setup_ms=receipt['screen']['setup_ms'],rss_mib=receipt['screen']['rss_peak_kib']/1024,cpu_model=receipt['cpu_model'],
                runner=receipt['runner'],reserve_calls=receipt['reserve']['rows']))
    write(out/'overall.csv',overall)
    write(out/'masks.csv',masks)
    (out/'frame_index.json').write_text(json.dumps(meta,indent=2)+'\n')
    for x in ('cells.csv','witness.csv','boundaries.json','refinement_needed.json','receipts.json'):
        (out/x).write_bytes((scored/x).read_bytes())
    print('durable',len(masks),'cell masks',sum(int(x['n']) for x in cases),'actual calls')
if __name__=='__main__':compact(*map(Path,sys.argv[1:5]),sys.argv[5:])
