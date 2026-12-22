"""Same-runner repeated frozen-seed performance comparison; matched eligible scans separately."""
import argparse,csv,pathlib
import numpy as np
from c0b3c2_prepare import require,write
def main(a):
    d={}
    for repeat in ('forward','reverse'):
        runs={}
        for mode in ('full','light','tiled'):
            with (a.root/repeat/mode/'native.csv').open() as f:rows=list(csv.DictReader(f))
            runs[mode]={x['source_ns']:x for x in rows}
        require(set(runs['full'])==set(runs['tiled']) and set(runs['light'])<=set(runs['full']),'common source sets')
        eligible=sorted(runs['light'])
        result={}
        for mode,rows in runs.items():
            def metrics(keys):
                v=np.array([float(rows[x]['total_ms']) for x in keys]);return dict(n=len(v),mean_ms=float(v.mean()),p95_ms=float(np.percentile(v,95)),sum_ms=float(v.sum()),rebuilds=sum(int(rows[x]['rebuilt']) for x in keys))
            result[mode]=dict(common_eligible=metrics(eligible),all_attempts=metrics(sorted(rows)))
        d[repeat]=result
    write(a.root/'same-runner-comparison.json',dict(repeats=d,same_runner=True,fresh_process_per_arm=True,frozen_seed_only=True,hard_realtime_qualified=False,promotion=False))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=pathlib.Path,required=True);main(p.parse_args())
