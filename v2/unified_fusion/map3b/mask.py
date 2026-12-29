"""Actual online Map-3-B source-time map availability masks; no GNSS changes."""
import csv,json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2f'))
import joint as j
p=j.p;P=j.P
CASES=('mid-gap-60s','return-gap-45s','gap-corridor-only')
def plan(case,roster):
    assert case in CASES
    a=P['largest_fixed_gap']['previous_source_ns'];b=P['largest_fixed_gap']['source_ns'];assert b-a==461_400_000_000
    S=1_000_000_000;mid=(a+b)//2
    if case=='mid-gap-60s':windows=[[mid-30*S,mid+30*S]]
    elif case=='return-gap-45s':windows=[[b-30*S,b+15*S]]
    else:windows=[[P['approval_ns'],a-10*S],[b+10*S,P['end_imu_ns']+1]]
    ts=[x['source_ns'] for x in roster];assert len(ts)==562 and ts==sorted(set(ts))
    masked=[t for t in ts if any(lo<=t<hi for lo,hi in windows)]
    assert len(masked)>35 and len(masked)<150
    return dict(stage='Map-3-B1-availability',case=case,source_time_only=True,unavailable_windows_ns=windows,masked_source_ns=masked,
        original_562_source_roster=True,gnss_gap_ns=[a,b],source_gap_predeclared=True,query_truth_read=False,spatial_tiles_evicted=False,
        source_schedule_not_causal_gnss_detection=True,promotion=False)
def prepare(o,prior,case):
    j.prepare(o,prior)
    p.write(o/'map-availability.json',plan(case,p.read(o/'roster.json')))
def replay(o,case):
    assert p.read(o/'map-availability.json')==plan(case,p.read(o/'roster.json'))
    j.replay(o,'K12-MS-guard')
def audit(o,case,baseline):
    j.audit(o,'K12-MS-guard')
    mask=p.read(o/'map-availability.json');assert mask==plan(case,p.read(o/'roster.json'))
    z=p.read(o/'JOINT-report.json');r=[json.loads(l) for l in (o/'run/producer.jsonl').open()]
    old=[json.loads(l) for l in (baseline/'arm/run/producer.jsonl').open()]
    assert [v['source_ns'] for v in old]==sorted(v['source_ns'] for v in r) or sorted(v['source_ns'] for v in old)==sorted(v['source_ns'] for v in r)
    old_by={x['source_ns']:x for x in old};now={x['source_ns']:x for x in r};m=set(mask['masked_source_ns'])
    assert {t for t,x in now.items() if x['reason']=='map_unavailable'}==m
    assert all(now[t]['source_scan_sha256']==old_by[t]['source_scan_sha256'] and 'geometry' not in now[t] for t in m)
    assert all(x['reason']!='published' for t,x in now.items() if t in m)
    eps={round(t/1e3) for t in m}
    with (o/'run/map_prior_decisions.csv').open() as ff:dec=list(csv.DictReader(ff))
    assert all(not any(round(float(x['epoch'])*1e6)+i in eps for i in (-1,0,1)) for x in dec)
    common=[t for t in now if t not in m and old_by[t]['reason']=='published' and now[t]['reason']=='published']
    diffs=[float(np.max(abs(np.array(now[t]['T_map_imu'])-np.array(old_by[t]['T_map_imu'])))) for t in common]
    assert len(common)>300 and max(diffs)<1e-9
    unchanged=[t for t in now if t not in m and old_by[t]['reason']==now[t]['reason']]
    mismatch=[dict(source_ns=t,old=old_by[t]['reason'],new=now[t]['reason']) for t in now if t not in m and t not in unchanged]
    assert all('deadline' in x['new'] for x in mismatch),mismatch
    eligible=len(r)-len(m);submitted=z['actual_graph_factors']['MapAbsolute']
    z.update(stage='Map-3-B1',availability_case=case,availability=mask,masked_scan_count=len(m),
        masked_would_publish_in_original=sum(old_by[t]['reason']=='published' for t in m),
        available_scans=eligible,available_geometry_coverage=z['producer_published']/eligible,
        available_graph_coverage=submitted/eligible,available_common_pose_count=len(common),available_common_actual_pose_delta_max=max(diffs),
        unavailable_scan_emissions=0,available_outcomes_changed=mismatch,all_gnss_cdr_exact=True,
        map_unavailable_experiment=True,online_map_matcher=True,formal_accuracy_admission=False,promotion=False)
    p.write(o/'JOINT-report.json',z);print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':
    mode=sys.argv[1];o=Path(sys.argv[2])
    if mode=='prepare':prepare(o,Path(sys.argv[3]),sys.argv[4])
    elif mode=='replay':replay(o,sys.argv[3])
    else:assert mode=='audit';audit(o,sys.argv[3],Path(sys.argv[4]))
