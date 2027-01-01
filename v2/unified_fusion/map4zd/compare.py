"""Independent paired scoring, read-only lock on Map-4Z-C references."""
import sys,json,os,csv
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
def r(p):return json.loads(p.read_text())
def main(out,case,old,control,deadline,delay):
    lock=r(H/'REFERENCE_LOCK.json')
    for name,root in [('map4ZC-outage-hf-score',old),('map4ZC-outage-match-score',control)]:
        receipt.meta(lock[name]);receipt.tree(lock[name],root)
    s=r(out/'report.json');a=r(case/'report.json');l=r(case/'live-report.json');trace=r(case/'online-trace.json')
    assert l['deadline_ms']==trace['deadline_ms']==deadline and l['injected_delay_ms']==trace['delay_ms']==delay
    assert l['policy']=='outage' and l['actual_HF_feedback'] and l['sensor_guard_ms']==deadline+50 and l['opportunities']==191
    refs=[r(p/'report.json') for p in (old,control)]
    assert all(s['common_ids']==o['common_ids'] and s['largest_fixed_gap_ns']==o['largest_fixed_gap_ns'] for o in refs)
    assert len(s['common_ids'])==18 and s['actual_joint_same_gnss_epochs']
    m=s['runtime_observation_metrics']['J050-dense'];assert m['map_input_count']==l['published'] and m['map_actual_factors']==a['map_count']
    assert a['actual_live_ros'] and a['feedback_proof']['verified_live_HF_seeds']==l['hf_feedback_attempts']
    rows=trace['rows'];attempts=[x for x in rows if 'wall_ms' in x];published=[x for x in rows if x['decision']=='publish']
    assert len(attempts)==l['attempts'] and len(published)==l['published']
    assert all(x['requested_delay_ms']==delay and x['measured_delay_ms']>=delay-.1 for x in attempts)
    assert all(x['source_to_ready_proxy_ms']<=deadline and x['imu_epoch_at_ready_ns']-x['source_ns']<=(deadline+50)*1_000_000 for x in published)
    assert all(x.get('late_after_publish_call',False)==(x['source_to_publish_proxy_ms']>deadline) for x in published)
    decisions=list(csv.DictReader((case/'arm/run/map_prior_decisions.csv').open()))
    events={}
    for x in decisions:events[x['event']]=events.get(x['event'],0)+1
    sensor_age=sorted((float(x['process_state'])-float(x['epoch']))*1e3 for x in decisions if x['event']=='submit')
    assert sensor_age
    age_report=dict(submit_events=len(sensor_age),max_ms=max(sensor_age),p95_ms=sensor_age[min(len(sensor_age)-1,int(.95*len(sensor_age)))],above_publisher_deadline=sum(x>deadline for x in sensor_age),event_counts=events,meaning='HF process-state epoch minus map measurement epoch; not DDS wall latency')
    def v(x):return {k:x[k]['xyz_rmse_m'] for k in ('all','inside_longest_fixed_gap','after_longest_fixed_gap')}
    result=dict(stage='Map-4Z-D-live-deadline-score',deadline_ms=deadline,delay_ms=delay,score_m=v(s['scores']['J050-dense']),reference_outage_hf=r(old/'live-comparison.json'),reference_outage_match=r(control/'live-comparison.json'),G_anchor_s4=v(s['scores']['G-anchor']),control_ids=s['common_ids'],attempted=l['attempts'],published=l['published'],map_factors=a['map_count'],map_factors_gap=m['map_actual_inside_fixed_gap'],counts=l['counts'],feedback_proof=a['feedback_proof'],source_to_publish_proxy_p95_ms=l['source_to_publish_proxy_p95_ms'],source_to_publish_proxy_max_ms=l['source_to_publish_proxy_max_ms'],matcher_wall_total_s=l['matcher_wall_total_s'],measured_injected_delay_total_s=l['measured_injected_delay_total_s'],late_after_publish_call=l['after_publish_deadline_exceeded'],recovery_step_m=m['max_world_step_first5s_after_gap_m'],max_output_gap_s=m['max_output_gap_s'],HF_process_state_age=age_report,physical_transport_latency_measured=False,CPU_load_stress=False,formal_accuracy=False,promotion=False)
    receipt.write(out/'deadline-comparison.json',result);print(result,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:5]),*map(int,sys.argv[5:7]))
