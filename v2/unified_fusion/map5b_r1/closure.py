"""Lock and synthesize the diagnostic 2x2, not a production profile promotion."""
import json,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
def main(out,root):
    out.mkdir(parents=True,exist_ok=True);lock=receipt.read(H/'ARTIFACT_LOCK.json')
    cases={};control=None;ids=None;verified={}
    for deadline in (200,250):
        for delay in (0,40):
            case=f'd{deadline}-delay{delay}';name=f'map4ZD-{case}-score';path=root/case
            verified[name]=receipt.meta(lock[name]);receipt.tree(lock[name],path)
            q=receipt.read(path/'deadline-comparison.json')
            assert q['deadline_ms']==deadline and q['delay_ms']==delay and not q['formal_accuracy'] and not q['promotion']
            if ids is None:ids=q['control_ids'];control=q['G_anchor_s4']
            assert len(ids)==18 and ids==q['control_ids'] and control==q['G_anchor_s4']
            assert q['feedback_proof']['verified_live_HF_seeds']==q['attempted'] and q['published']==q['map_factors']==q['HF_process_state_age']['submit_events']
            assert q['late_after_publish_call']==0 and q['HF_process_state_age']['above_publisher_deadline']==0 and q['max_output_gap_s']<=.06
            cases[case]={k:q[k] for k in ('score_m','attempted','published','map_factors','map_factors_gap','counts','source_to_publish_proxy_p95_ms','source_to_publish_proxy_max_ms','recovery_step_m','max_output_gap_s','HF_process_state_age')}
    d0=cases['d250-delay0'];d40=cases['d250-delay40'];d200=cases['d200-delay40']
    passes=d0['counts'].get('deadline_miss',0)==d40['counts'].get('deadline_miss',0)==0 and d40['map_factors']>=d0['map_factors'] and d40['map_factors']>d200['map_factors'] and abs(d40['score_m']['all']-d0['score_m']['all'])<=.002
    result=dict(stage='Map-4Z-E-diagnostic-closure',verified_artifacts=verified,cases=cases,control_ids=ids,GNSS_only_control_m=control,deadline_250ms_diagnostic_candidate=passes,configured_sensor_clock_guard_ms=300,additional_delay_ms=40,scope='only Stadgarten seq2, controlled worker sleep, fixed raw sensor CDR and frozen GNSS sigma-floor x4 diagnostic',production_default_changed=False,physical_DDS_latency_measured=False,actual_CPU_load_stress=False,formal_accuracy=False,promotion=False,next='apply candidate to separately qualified cross-dataset scenarios; no additional one-sequence threshold tuning')
    # Python identifier cannot begin with digit; use explicit dictionary key below.
    receipt.write(out/'closure.json',result);print(json.dumps(result),flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
