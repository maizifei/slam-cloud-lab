"""Publish a truthful partial report even when an individual native case failed."""
import argparse,json,pathlib,os
HERE=pathlib.Path(__file__).resolve().parent
REQ=json.loads((HERE/'request.json').read_text())
def run(root):
    results={};blocked={}
    for d,cfg in REQ['cases'].items():
        xs=[p for p in root.rglob('result.json') if p.parent.name==d]
        if len(xs)!=1:
            blocked[d]='missing or ambiguous native paired result'
            continue
        r=json.loads(xs[0].read_text())
        if r['experiment_id']!=REQ['experiment_id'] or r['dataset']!=d or r['sequence']!=cfg['sequence'] or r['status']!='native_paired_evaluated' or not r['native_rerun'] or r['algorithm_tuning'] or r['promotion'] or r['map_enabled'] or r['reference_sha256']!=cfg['reference_sha256'] or r['run_id']!=os.getenv('GITHUB_RUN_ID') or r['revision']!=os.getenv('GITHUB_SHA'):
            blocked[d]='invalid native receipt/reference/run identity';continue
        results[d]=r
    q=dict(experiment_id=REQ['experiment_id'],native_paired_cases=list(results),blocked_cases=blocked,all_three_native_paired_pass=len(results)==3,framework_full_qualified=False,remaining_framework_gates=['local-only native start and controlled GNSS degradation/recovery','frozen map regression'],cross_dataset_mean_or_rank=None,promotion=False,results=results)
    (root/'summary.json').write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
    print('Native paired cases',list(results),'blocked',blocked,flush=True)
    if blocked:raise SystemExit(1)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=pathlib.Path,required=True);run(p.parse_args().root)
