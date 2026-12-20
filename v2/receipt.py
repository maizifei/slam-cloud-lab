#!/usr/bin/env python3
import argparse,json,pathlib,subprocess,sys
from resolve import canonical,digest,require
def main():
    p=argparse.ArgumentParser();p.add_argument('--plan',type=pathlib.Path,required=True);p.add_argument('--statuses',required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--repo',required=True);p.add_argument('--run-id',required=True);p.add_argument('--attempt',required=True);p.add_argument('--head',required=True);a=p.parse_args()
    plan=json.loads(a.plan.read_text())
    check=dict(plan);h=check.pop('plan_sha256');require(digest(canonical(check))==h,'plan digest mismatch')
    statuses=json.loads(a.statuses);selected={x['id'] for x in plan['datasets']};execute=plan['mode']=='execute'
    expected={key:('success' if execute and key in selected else 'skipped') for key in ('rtk-slam','msn-de','i2nav-robot')}
    artifacts=[];missing=[]
    if execute:
        raw=subprocess.check_output(['gh','api','--paginate','--slurp',f'repos/{a.repo}/actions/runs/{a.run_id}/artifacts?per_page=100'],text=True)
        rows=[x for page in json.loads(raw) for x in page['artifacts']]
        attempt=json.loads(subprocess.check_output(['gh','api',f'repos/{a.repo}/actions/runs/{a.run_id}/attempts/{a.attempt}'],text=True))
        started=attempt.get('run_started_at')
        require(started is not None,'attempt start not available')
        byname={x['name']:x for x in rows if x['created_at']>=started and not x['expired']}
        for name in plan['expected_artifacts']:
            if name not in byname:missing.append(name)
            else:artifacts.append({k:byname[name][k] for k in ('id','name','digest','size_in_bytes','expires_at')})
    ok=statuses==expected and not missing
    receipt={'experiment_id':plan['experiment_id'],'plan_sha256':h,'run_id':int(a.run_id),'attempt':int(a.attempt),'head_sha':a.head,'mode':plan['mode'],'planned_cases':plan['case_count'],'executed_cases_claimed_by_workflows':plan['case_count'] if ok and execute else None,'expected_job_statuses':expected,'actual_job_statuses':statuses,'expected_artifacts_missing':missing,'artifacts':artifacts,'dispatch_integrity_pass':ok,'accuracy_status':'see recipe-local metrics/gates' if execute else 'not_run','promotion':False}
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(receipt,indent=2)+'\n')
    print(json.dumps(receipt,indent=2))
    if not ok:sys.exit('execution plan did not match actual run records')
if __name__=='__main__':main()
