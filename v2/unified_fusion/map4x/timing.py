"""Instrument frozen feedback shadow, not ROS end-to-end timing; no matching logic changes."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def replace(s,a,b):
    assert s.count(a)==1,(a,s.count(a));return s.replace(a,b)
def run(query,prefix,batch,reference,previous,out):
    fn=H.parent/'map4w/dense_shadow.py';src=fn.read_text()
    src=replace(src,'import sys,collections','import sys,collections,time')
    src=replace(src,'    for t in chosen:\n','    for t in chosen:\n        _map4x_wall=time.perf_counter_ns();_map4x_cpu=time.process_time_ns()\n')
    src=replace(src,'        rows.append(row)\n','        row["wall_ms"]=(time.perf_counter_ns()-_map4x_wall)/1e6\n        row["cpu_ms"]=(time.process_time_ns()-_map4x_cpu)/1e6\n        rows.append(row)\n')
    scope=dict(__file__=str(fn),__name__='map4x_profiled_frozen')
    exec(compile(src,str(fn),'exec'),scope)
    out.mkdir(parents=True,exist_ok=True);scope['probe']('feedback',query,prefix,batch,reference,out)
    a=json.loads((out/'report.json').read_text());b=json.loads((previous/'report.json').read_text())
    assert a['map_sha256']==b['map_sha256'] and a['same_roster_sha256']==b['same_roster_sha256'] and a['policy']==b['policy']=='feedback'
    assert [x['source_ns'] for x in a['rows']]==[x['source_ns'] for x in b['rows']]
    mismatches=[];max_pose=0.
    for x,y in zip(a['rows'],b['rows']):
        if x['independent_split_pass']!=y['independent_split_pass'] or x['seed_from_accepted_ns']!=y['seed_from_accepted_ns']:mismatches.append(x['source_ns'])
        if x['independent_split_pass'] and y['independent_split_pass']:max_pose=max(max_pose,float(np.max(abs(np.array(x['T_map_imu'])-np.array(y['T_map_imu'])))))
    def summary(rows,key):
        v=np.array([r[key] for r in rows],float)
        return dict(n=len(v),median_ms=float(np.median(v)),p95_ms=float(np.percentile(v,95)),p99_ms=float(np.percentile(v,99)),max_ms=float(v.max()),within200ms=int((v<=200).sum()),within500ms=int((v<=500).sum()))
    q=dict(stage='Map-4X-single-frame-feedback-compute-profile',frozen_source_sha256=sha(fn),previous_report_sha256=sha(previous/'report.json'),same_roster=True,decision_seed_mismatch_epochs_ns=mismatches,max_common_accepted_matrix_delta=max_pose,all_wall=summary(a['rows'],'wall_ms'),accepted_wall=summary([r for r in a['rows'] if r['independent_split_pass']],'wall_ms'),all_cpu=summary(a['rows'],'cpu_ms'),scope='per selected scan PCD load + seed/guard/split; excludes map startup, live ROS transport/queue/HF integration',live_timing_claim=False,deadline_counts_diagnostic_only=True,promotion=False)
    (out/'timing-report.json').write_text(json.dumps(q,indent=2)+'\n');print(q,flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
