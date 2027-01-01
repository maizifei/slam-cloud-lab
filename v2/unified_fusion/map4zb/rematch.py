"""Map-4Z-B: fresh causal matching on a locked source map/scan roster.
Recompute only scheduled attempts, with measured compute budget. Not live ROS.
The archived LIO CDR delivery is an explicit proxy for scan availability.
"""
import sys,time,collections,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
from joint_tapes import p,read,write,sha,I,L,G,A,M,contract
from dense_shadow import verify_tape,scan_rows,pcd,GuardModels,solve_guard,split,support,g,mat
NS=10**9
def run(policy,query,prefix,batch,reference,tapes,timing,out):
    assert policy in ('dense','outage','hybrid20')
    c=contract();qroot=tapes/'J050';q=read(qroot/'input.json');z=read(qroot/'map-plan.json');src=read(qroot/'source.json')
    raw=list(p.rows(qroot/'bag'));assert p.fingerprint(raw)==q and p.compact(q)==read(tapes/'prepare-report.json')['bags']['J050']
    assert all(p.compact(q)[k]==c['shared_fingerprints'][k] for k in (I,L,G,A))
    assert z['approval_ns']==c['approval_ns'] and z['bootstrap_ns']==c['boot_ns'] and z['source_bootstrap']['anchor_b1_report_sha256']==c['query_shadow_sha256']
    verify_tape(query,'stadtgarten_seq2');old=read(prefix/'report.json');b=read(batch/'report.json');ref=read(reference/'report.json');historical=read(timing/'report.json')
    assert sha(batch/'map.pcd')==b['map_sha256']==ref['map_sha256']==historical['map_sha256']==c['source_map_sha256']==z['map_sha256']
    assert ref['query_manifest_sha256']==old['query_manifest_sha256']==historical['query_manifest_sha256']==sha(query/'source-manifest.json')
    assert sha(reference/'report.json')==c['query_shadow_sha256'] and ref['source_report_sha256']==sha(batch/'report.json') and b['survey_gate_only'] and not b['query_data_used'] and ref['no_query_survey']
    arr=scan_rows(query);epochs=np.array([t for _,t,_ in arr],np.int64);ix={t:k for k,(_,t,_) in enumerate(arr)}
    original={r['source_ns'] for r in old['rows']};available=old['query_seed_available_ns']
    i=np.searchsorted(epochs,np.arange(available+1,epochs[-1]+1,5*NS,dtype=np.int64));chosen=sorted(set(epochs[i[i<len(epochs)]].tolist())|original)
    assert chosen==[r['source_ns'] for r in historical['rows']] and hashlib.sha256(np.array(chosen,np.int64).tobytes()).hexdigest()==historical['same_roster_sha256']
    lio_delivery={p.epoch(v):d for n,d,v in raw if n==L};assert len(lio_delivery)==q[L]['count'];assert sorted(lio_delivery)==q[L]['header_ns']
    gt=[d for n,d,v in raw if n==G];assert gt==[r['delivery_ns'] for r in src['gnss_rows']]==sorted(set(gt))
    im=np.array(q[I]['header_ns'],np.int64);boot=z['bootstrap_ns'];approval=z['approval_ns'];assert boot in ix
    # Exact surveyed-source-derived anchor; no reuse of post-approval archived poses.
    anchor_T=np.array(z['source_bootstrap']['T_map_imu_at_bootstrap']);Aseed=anchor_T@np.linalg.inv(mat(arr[ix[boot]][2]))
    last_seed=boot;seed_available=approval;pending=None;busy_until=approval;last_fix=None;recover=None;j=0;last_attempt=None
    model=GuardModels(batch/'map.pcd');rows=[];selected=[];counts=collections.Counter();ages=[]
    start=time.perf_counter_ns()
    for t in chosen:
        if t<=approval:continue
        row=dict(source_ns=int(t),original_roster=t in original,decision='not_processed')
        rows.append(row)
        if t not in lio_delivery or t+250_000_000>im[-1]:row['decision']='no_LIO_or_tail_support';counts[row['decision']]+=1;continue
        arrival=int(lio_delivery[t]);assert arrival>=t
        if pending is not None and pending[0]<=arrival:
            seed_available,last_seed,Aseed=pending;pending=None
        assert seed_available<=arrival and last_seed<t
        while j<len(gt) and gt[j]<=arrival:
            if last_fix is not None and gt[j]-last_fix>=2*NS:recover=gt[j]
            last_fix=gt[j];j+=1
        stale=last_fix is None or arrival-last_fix>=2*NS
        hold=recover is not None and arrival-recover<=5*NS
        periodic=last_attempt is None or arrival-last_attempt>=20*NS
        take=policy=='dense' or stale or hold or (policy=='hybrid20' and periodic)
        row.update(arrival_ns=arrival,latest_delivered_fix_ns=last_fix,recovery_start_ns=recover,stale=stale,recovery_hold=hold,periodic_due=periodic,seed_from_accepted_ns=int(last_seed),seed_available_ns=int(seed_available))
        if not take:row['decision']='policy_skip';counts[row['decision']]+=1;continue
        if arrival<busy_until or pending is not None:row['decision']='busy_drop';counts[row['decision']]+=1;continue
        last_attempt=arrival;pp,tt,v=arr[ix[t]];assert tt==t;T=mat(v);seed=Aseed@T
        w=time.perf_counter_ns();cpu=time.process_time_ns()
        x=pcd(pp);s=support(model.base,g.ds(x),seed);V,d=solve_guard(model,x,seed)
        check=split(model.model if d['route']=='MS-fallback' else model.base,x,seed) if V is not None else None
        elapsed=time.perf_counter_ns()-w;cpu_elapsed=time.process_time_ns()-cpu
        # Real compute, replay-clock mapped; reserve 10 ms for unmeasured transport.
        finish=arrival+elapsed+10_000_000;busy_until=finish;age=(finish-t)/1e6;ages.append(age)
        guard_ok=bool(V is not None and check['passed']);deadline_ok=finish<=t+200_000_000
        row.update(wall_ms=elapsed/1e6,cpu_ms=cpu_elapsed/1e6,finish_ns=int(finish),source_to_finish_ms=age,seed_support=s,guard=d,split=check,independent_split_pass=guard_ok,deadline_pass=deadline_ok)
        if not deadline_ok:row['decision']='deadline_miss'
        elif not guard_ok:row['decision']='guard_reject'
        else:
            dtime=int(im[np.searchsorted(im,t+200_000_000)]);assert finish<=dtime and 200_000_000<=dtime-t<=250_000_000
            assert np.isfinite(V).all() and abs(np.linalg.det(V[:3,:3])-1)<1e-7
            row.update(decision='publish',delivery_ns=dtime,T_map_imu=V.tolist())
            selected.append(dict(source_ns=int(t),delivery_ns=dtime,T_map_imu=V.tolist(),record=dict(measurement=dict(position_m=V[:3,3].tolist(),orientation_xyzw=Rotation.from_matrix(V[:3,:3]).as_quat().tolist())),seed_from_accepted_ns=int(last_seed)))
            pending=(dtime,int(t),V@np.linalg.inv(T))
        counts[row['decision']]+=1
    assert sum(counts.values())==len(rows) and len(rows)==191
    assert len(selected)==counts['publish']>0
    a,bg=z['largest_fixed_gap_ns'];inside=sum(a<r['source_ns']<bg for r in selected);assert inside>0
    # Prove that no skipped, rejected, or late result entered feedback.
    delivered={boot:approval}
    for row in rows:
        if 'seed_from_accepted_ns' in row:
            assert delivered[row['seed_from_accepted_ns']]==row['seed_available_ns']<=row['arrival_ns']
        if row['decision']=='publish':delivered[row['source_ns']]=row['delivery_ns']
    attempted=len(ages);assert attempted==sum(counts[k] for k in ('publish','deadline_miss','guard_reject'))
    result=dict(stage='Map-4Z-B-fresh-rematch',policy=policy,source_map_sha256=c['source_map_sha256'],query_manifest_sha256=sha(query/'source-manifest.json'),roster_sha256=historical['same_roster_sha256'],opportunities=len(rows),attempted=attempted,published=len(selected),inside_longest_fixed_gap=inside,counts=dict(counts),p50_source_to_finish_ms=float(np.median(ages)),p95_source_to_finish_ms=float(np.percentile(ages,95)),max_source_to_finish_ms=float(max(ages)),matcher_wall_total_s=sum(r.get('wall_ms',0) for r in rows)/1e3,elapsed_s=(time.perf_counter_ns()-start)/NS,gnss_decision_clock='archived GNSS CDR delivery <= LIO delivery proxy for scan availability',publication_clock='first IMU header >= source+200ms; measured compute + 10ms reserved transport must finish before source+200ms',feedback_only_past_delivered_match=True,postapproval_archived_match_pose_used=False,rows=rows,map_rows=selected,no_query_survey=True,actual_live_ros=False,hf_feedback=False,promotion=False)
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',result);print({k:v for k,v in result.items() if k not in ('rows','map_rows')},flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
