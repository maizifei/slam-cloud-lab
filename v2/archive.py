#!/usr/bin/env python3
"""Incremental Actions evidence ledger. Archive only named, compact files from trusted artifacts."""
import argparse, hashlib, html, json, os, pathlib, re, subprocess, tempfile, zipfile
from collections import defaultdict
from datetime import datetime, timezone

MAX_MEMBER=4*1024**2
MAX_ZIP=160*1024**2
MAX_BATCH=1600*1024**2
MAX_COMPACT=24*1024**2
# Keep computed metrics, contracts, effective parameters, checksums and narrow test output.
JSON_NAMES={
 'summary.json','metrics.json','comparison.json','accuracy.json','gates.json','gate.json',
 'runner-source.json','input-manifest.json','cache-receipt.json','expected_receipt_manifest.json','bundle-manifest.json','source-receipt.json','calibration.json','repeatability.json','contract.json','contract_used.json','conversion.json','map_manifest.json',
 'map_enu_calibration.json','initial_hypothesis.json','sha256.json','provenance.json','d1_provenance.json','diagnostic_build_comparison.json',
 'resolved-plan.json','plan-attempt.json','execution-receipt.json','gate-migration.json','b1-diagnostics.json',
 'run12-summary.json','run12_all.json','legacy-revisions.json','historical_d_audit.json','native_rate_audit.json','enu_origin.json','source_map_manifest.json','baseline_c_initial_hypothesis.json','baseline_c_map_enu_calibration.json','baseline_c_metrics.json','run13rp1-summary.json','run13rp2-summary.json','paired_metrics.json',
 'trajectory_stats.json','runtime.json','fusion_summary.json','adapter_summary.json',
 'association_input.json','association_audit.json','sensor_delivery_audit.json',
 'receipt_conversion.json','explicit_gate_audit.json','rp2_integrity.json','startup_gate.json',
 'quality_accuracy.json','gnss_quality_segments.json','gate_decisions.json','input_audit.json',
 'volume_manifest.json','archive_members.json','selection.json','source.json','manifest.json',
 'disk-budget.json','build-receipt.json','qualification.json','evaluation.json','checkpoint_summary.json','run13e1_all.json','run13e1r2_all.json','run13rp3a-summary.json','run13rp3b-summary.json','antenna_metrics.json','rate_comparison.json','gnss_audit.json','bag_audit.json','sidecar_audit.json','inventory.json','audit-full.json',
 'evaluation_summary.json','source-revisions.json','integrity.json','reference-audit.json','prior-input-lock.json','retained-arm-lock.json','packet-source.json','dense-packet-source.json','prior-b1.json','prior-b1d.json','seed-search.json','yaw-search.json','capability-registry.json','fault-injection.json','prior-b2b.json','prior-c1.json','observation-contract.json'
}
TEXT_NAMES={'isolation.txt','source-revisions.txt','plan-check.txt','binary-sha256.txt','cache-fingerprints.txt','dataset_manifest.txt','equivalence.txt','self-test.txt','adapter-self-test.txt',
 'gate-migration.patch','hf-diagnostic-instrumentation.patch','super-lio-gravity-experiment.patch',
 'converted_hashes.txt','dataset.sha256','experiment_stage.txt','e2d-header-sha256.txt',
 'replay_exit_codes.txt','map.sha256','matcher-sha256.txt','geometry-selftest.txt','cpu-environment.txt','acl-selftest.txt'}
YAML_NAMES={'adapter_params.yaml','experiment.yaml','super_lio.yaml','hf_core.yaml',
 'localization.yaml','baseline_c_localization.yaml','mapping.yaml','sensor_qos.yaml','imu_qos.yaml','converted-metadata.yaml'}
# Do not publish logs, credentials, signed download URLs or raw sensor or truth files.
SENSITIVE=re.compile(rb'(?i)(?:access[_-]?token|refresh[_-]?token|client[_-]?secret|authorization|password|rclone_config|kaggle_key)\s*["\x27]?\s*[:=]\s*["\x27]?[^\s"\x27,}]+|https?://[^\s"\x27]+[?&](?:sig|token|x-amz-signature|access_token)=|-----BEGIN [A-Z ]*PRIVATE KEY-----')
SAFE_PATH=re.compile(r'^[A-Za-z0-9_. /+-]+$')
SPECIAL_NAMES=re.compile(r'(?:summary|comparison|diagnostic|equivalence|overlay|run14|run12|run13rp[123]|b1-campus|v2-|access-07-[de]|compact-dataset|catalog|inventory|jazzy-build-evidence|dataset-source-)',re.I)
RAW_ART=re.compile(r'^i2nav-building00-(?:full|125s)|(?:reduced|raw)[-_]bag|^v2-map-recovery|^v2-p1-07-a2-b2-a-dense-packets',re.I)

def dump(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False)+'\n')
def sha(data): return hashlib.sha256(data).hexdigest()
def fsha(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def allow_member(name):
    p=pathlib.PurePosixPath(name)
    if p.is_absolute() or '..' in p.parts or not SAFE_PATH.fullmatch(name) or len(name)>240:
        return False
    n=p.name
    return (n in JSON_NAMES or n in TEXT_NAMES or n in YAML_NAMES or
            (n.endswith('.yaml') and 'rendered-parameter-matrix' in p.parts and n in {'C00.yaml','C01.yaml','C10.yaml','C11.yaml'}))
def extract(zip_path,dest):
    saved=[]; skipped=[]; total=0; seen=set()
    with zipfile.ZipFile(zip_path) as z:
        for member in z.infolist():
            n=member.filename
            if member.is_dir() or not allow_member(n):continue
            if n in seen: raise ValueError("duplicate ZIP path")
            seen.add(n)
            if member.file_size>MAX_MEMBER or total+member.file_size>MAX_COMPACT:
                skipped.append({'path':n,'reason':'compact_size_limit'});continue
            raw=z.read(member)
            try:
                raw.decode('utf8')
                if n.endswith('.json'): json.loads(raw,parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
            except (UnicodeError,ValueError):
                skipped.append({'path':n,'reason':'invalid_text_or_json'});continue
            if SENSITIVE.search(raw):
                skipped.append({'path':n,'reason':'sensitive_pattern'});continue
            target=dest/n; target.parent.mkdir(parents=True,exist_ok=True)
            target.write_bytes(raw)
            total+=len(raw); saved.append({'path':n,'sha256':sha(raw),'bytes':len(raw)})
    return {'files':saved,'skipped_allowlisted':skipped,'bytes':total}
def pages(endpoint,key):
    p=subprocess.run(['gh','api','--paginate','--slurp',endpoint],check=True,capture_output=True,text=True)
    return [v for page in json.loads(p.stdout) for v in page[key]]
def get(endpoint):
    return json.loads(subprocess.check_output(['gh','api',endpoint],text=True))
def pick(obj,keys):return {k:obj.get(k) for k in keys.split()}
def run_record(r,attempt,jobs):
    out=pick(r,'id name path head_branch head_sha event status conclusion created_at updated_at run_started_at html_url run_number')
    out['attempt']=attempt
    out['referenced_workflows']=[pick(w,'path sha ref') for w in r.get('referenced_workflows',[])]
    out['jobs']=[{**pick(j,'id name status conclusion started_at completed_at html_url run_attempt'),
                   'steps':[pick(s,'name number status conclusion started_at completed_at') for s in j.get('steps',[])]} for j in jobs]
    out['execution_status']=out['conclusion'];out['accuracy_status']='see archived per-case gates; workflow success alone is not accuracy'
    return out
def archive(repo,root,only_run=None):
    root.mkdir(parents=True,exist_ok=True)
    runs=pages(f'repos/{repo}/actions/runs?per_page=100','workflow_runs')
    arts=pages(f'repos/{repo}/actions/artifacts?per_page=100','artifacts')
    byrun=defaultdict(list)
    for a in arts:byrun[a['workflow_run']['id']].append(a)
    current={r['id']:r for r in runs}
    # Every attempt has its own record; refresh pending/failure observations without overwriting data evidence.
    for r in runs:
        if r['status']!='completed':continue
        for attempt in range(1,r['run_attempt']+1):
            path=root/'runs'/str(r['id'])/f'attempt-{attempt}.json'
            if path.exists() and json.loads(path.read_text()).get('jobs_status')=='complete':continue
            try:
                old=r if attempt==r['run_attempt'] else get(f'repos/{repo}/actions/runs/{r["id"]}/attempts/{attempt}')
                jobs=pages(f'repos/{repo}/actions/runs/{r["id"]}/attempts/{attempt}/jobs?per_page=100','jobs')
                v=run_record(old,attempt,jobs);v['jobs_status']='complete'
            except (subprocess.CalledProcessError,KeyError,ValueError):
                v=run_record(r,attempt,[]);v['jobs_status']='unavailable'
                if attempt!=r['run_attempt']:v['status']=v['conclusion']=None;v['execution_status']=None
            dump(path,v)
    total=0;new=0
    # Critical historical runs and current requested run first, then nearest expiry.
    critical={49222520166,49248203303,49256953733,49955150084,49937830989,49950057641,49955149814,49962045421,50562789561,50562308822,50507208060}
    def order(a):
        rid=a['workflow_run']['id']
        return (0 if rid==only_run or a['name'].startswith(('v2-resolved-plan','v2-execution-receipt')) else 1 if rid in critical else 2,a['expires_at'],a['size_in_bytes'])
    for a in sorted(arts,key=order):
        aid=a['id']; rid=a['workflow_run']['id']; folder=root/'artifacts'/str(aid)
        path=folder/'manifest.json'
        if path.exists():
            old=json.loads(path.read_text())
            if old.get('archive_status')=='compact_saved' or (old.get('allowlist_revision')==3 and old.get('archive_status')=='no_allowed_members'):continue
        meta=pick(a,'id name size_in_bytes digest created_at expires_at expired')
        meta['allowlist_revision']=3;meta['run_id']=rid;meta['url']=f'https://github.com/{repo}/actions/runs/{rid}/artifacts/{aid}'
        if a['expired']:meta['archive_status']='expired'
        elif rid not in current or (current[rid].get('head_repository') or {}).get('full_name') not in (repo, None) or current[rid].get('event')=='pull_request':meta['archive_status']='metadata_only_untrusted_run'
        elif RAW_ART.search(a['name']):meta['archive_status']='raw_data_not_archived'
        elif a['size_in_bytes']>MAX_ZIP:meta['archive_status']='archive_size_limit'
        elif not SPECIAL_NAMES.search(a['name']) and not a['name'].startswith(('rp','access-','run','benchmark-')):
            meta['archive_status']='metadata_only_unclassified'
        elif total+a['size_in_bytes']>MAX_BATCH:meta['archive_status']='deferred_batch_budget'
        else:
            total+=a['size_in_bytes']
            try:
                with tempfile.TemporaryDirectory() as td:
                    z=pathlib.Path(td)/'evidence.zip'
                    with z.open('wb') as f:
                        subprocess.run(['gh','api',f'repos/{repo}/actions/artifacts/{aid}/zip'],stdout=f,stderr=subprocess.PIPE,check=True)
                    actual=fsha(z);expected=a.get('digest')
                    if not expected or expected!='sha256:'+actual:raise ValueError('archive digest missing/mismatch')
                    report=extract(z,folder/'files')
                meta.update(report,zip_sha256=actual,archive_status='compact_saved' if report['files'] else 'no_allowed_members')
                new+=1
            except (OSError,ValueError,zipfile.BadZipFile,subprocess.CalledProcessError) as exc:
                meta['archive_status']='download_or_validation_failed';meta['error_type']=type(exc).__name__
        dump(path,meta)
    # Rebuild index from durable records, including artifacts no longer listed by API.
    index=[]
    for p in sorted((root/'runs').glob('*/attempt-*.json')):
        r=json.loads(p.read_text());index.append(pick(r,'id name path head_branch head_sha attempt status conclusion created_at html_url jobs_status'))
    by_id=defaultdict(list)
    for entry in index:by_id[entry['id']].append(entry)
    av=[]
    for p in sorted((root/'artifacts').glob('*/manifest.json')):
        a=json.loads(p.read_text());live=next((x for x in byrun.get(a['run_id'],[]) if x['id']==a['id']),None)
        row=pick(a,'id name run_id digest size_in_bytes expires_at archive_status url')
        row['live']=bool(live and not live['expired']);row['compact_file_count']=len(a.get('files',[]))
        row['attempt']=None
        # API artifact metadata has no attempt field. For repeated runs use the recorded attempt start bounds.
        attempts=[]
        for item in by_id.get(a['run_id'],[]):
            rec=json.loads((root/'runs'/str(a['run_id'])/f"attempt-{item['attempt']}.json").read_text())
            if rec.get('run_started_at') and rec['run_started_at']<=a['created_at']:attempts.append((rec['run_started_at'],item['attempt']))
        if attempts:row['attempt']=max(attempts)[1]
        row['experiment_id']=artifact_experiment_id(p.parent/'files',by_id.get(a['run_id'],[]))
        av.append(row)
    summary={'schema_version':2,'runs':index,'artifacts':av}
    dump(root/'index.json',summary);render_index(root,summary)
    print(f'ledger: {len(index)} attempts, {len(av)} artifacts, {new} downloaded this pass')
    print('archive status:',dict(__import__('collections').Counter(a['archive_status'] for a in av)))
# A run may contain upstream normalization and current replay plans.
EXPERIMENT_ID=re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$')
RUN_ID_PREFIX=re.compile(r'^(V2-P[0-9]+-[0-9]{2}(?:-[A-Z0-9]+)+)(?=\s|$)')
def artifact_experiment_id(files,runs):
    run_ids={m.group(1) for r in runs if (m:=RUN_ID_PREFIX.match(r.get('name') or ''))}
    declared=set()
    if files.is_dir():
        for name in ('resolved-plan.json','execution-receipt.json','qualification.json','repeatability.json'):
            for path in files.rglob(name):
                try:
                    d=json.loads(path.read_text())
                    if not isinstance(d,dict):continue
                    vals=[d.get('experiment_id')]
                    if isinstance(d.get('request'),dict):vals.append(d['request'].get('experiment_id'))
                    declared.update(x for x in vals if isinstance(x,str) and EXPERIMENT_ID.fullmatch(x))
                except (OSError,ValueError):continue
    if len(run_ids)==1:
        run_id=next(iter(run_ids))
        sub={x for x in declared if re.fullmatch(re.escape(run_id)+r'[0-9]+',x)}
        return next(iter(sub)) if len(sub)==1 else run_id
    if len(declared)==1:return next(iter(declared))
    return None

def render_index(root,index):
    def cell(v):
        return html.escape(str(v if v is not None else 'unknown')).replace('|','\\|').replace('\n',' ').replace('\r',' ')
    lines=['# SLAM Cloud Lab v2 实验账本','','可使用浏览器查找实验名、Run ID、分支、SHA、Artifact ID 或数据集。所有时间为 UTC。每次归档更新此页。','',
           '执行次数：'+str(len(index['runs']))+'；产物数：'+str(len(index['artifacts']))+'；已提取紧凑证据：'+str(sum(x['archive_status']=='compact_saved' for x in index['artifacts']))+'。','',
           '工作流成功仅表示该工作流的检查通过，算法精度需看证据中的指标和资格记录。','',
           '## 执行记录','','| Run / Attempt | 工作流 | 实验 ID | 状态 | 分支 | 提交 | 作业和产物 |','|---|---|---|---|---|---|---|']
    grouped=defaultdict(list)
    for x in index['artifacts']:grouped[x['run_id']].append(x)
    for r in sorted(index['runs'],key=lambda x:(x.get('created_at') or '',x['attempt']),reverse=True):
        rid=r['id'];attempt=r['attempt'];ars=[x for x in grouped[rid] if x['attempt'] in (attempt,None)]
        exp=', '.join(sorted({x['experiment_id'] for x in ars if x.get('experiment_id')})) or '—'
        num=sum(x['compact_file_count'] for x in ars)
        lines.append('| ['+str(rid)+'/'+str(attempt)+']('+r['html_url']+') | '+cell(r['name'])+' | '+cell(exp)+' | '+cell(r['conclusion'])+' | '+cell(r['head_branch'])+' | `'+cell(r['head_sha'][:10])+'` | [记录](runs/'+str(rid)+'/attempt-'+str(attempt)+'.json) · '+str(len(ars))+' 产物 · '+str(num)+' 文件 |')
    lines+=['','## 产物清单','','| Artifact | 来源 Run | 归档状态 | 紧凑文件 | 原产物到期 (UTC) | 在线 |','|---|---|---|---:|---|---|']
    for a in sorted(index['artifacts'],key=lambda x:(x['expires_at'],x['id'])):
        aid=str(a['id'])
        lines.append('| ['+aid+']('+a['url']+') '+cell(a['name'])+' | '+str(a['run_id'])+' | [ '+cell(a['archive_status'])+' ](artifacts/'+aid+'/manifest.json) | '+str(a['compact_file_count'])+' | '+cell(a['expires_at'])+' | '+('yes' if a['live'] else 'no')+' |')
    lines+=['','JSON 全量索引为 [index.json](index.json)。归档清单给出每个已保存文件的 SHA-256、大小和相对路径；在相应 Artifact 文件夹的 files 目录中查看。','']
    (root/'INDEX.md').write_text('\n'.join(lines))
def main():
    p=argparse.ArgumentParser();p.add_argument('--repo',required=True);p.add_argument('--root',type=pathlib.Path,required=True);p.add_argument('--run',type=int);a=p.parse_args()
    archive(a.repo,a.root,a.run)
if __name__=='__main__':main()



