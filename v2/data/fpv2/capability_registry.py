"""Build the FPV2 candidate capability registry from immutable prior evidence.

Separate provider acquisition and normalizer qualification from consumer runtime,
conditional reference and future fusion benchmark eligibility. No estimator run.
"""
import argparse,contextlib,json,os,sys,tempfile,zipfile
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent));sys.path.insert(0,str(HERE.parent.parent))
from capability_preview import REQUIREMENTS,preview
from map_checkpoint import gh_download
REQ=HERE/'c5a-request.json'
def need(ok,msg):
    if not ok:raise ValueError(msg)
def read(path):return json.loads(path.read_text())
def write(path,data):path.write_text(json.dumps(data,indent=2,sort_keys=True,allow_nan=False)+'\n')
def member(z,name):
    need(z.namelist().count(name)==1 and z.getinfo(name).file_size<=4*1024**2,'member lock')
    return json.loads(z.read(name))
def derive(a,r):
    def q(k,n='qualification.json'):return member(a[k],n)
    pr=q('parking_runtime','replay/qualification.json');pn=q('parking_runtime','normalization/qualification.json')
    pp=q('parking_runtime','replay/resolved-plan.json')
    pc=q('parking_reference');px=q('parking_coordinates')
    tr=q('transition_runtime','replay/qualification.json');tn=q('transition_runtime','normalization/qualification.json')
    tp=q('transition_runtime','replay/resolved-plan.json')
    ts=q('transition_semantics');tq=q('transition_reference');ta=q('transition_reference','reference-audit.json')
    need(pr['experiment_id']=='V2-P1-06-C3-B-B-R' and pr['qualification_pass'] and pr['transport_exact_pass'] and pr['corrected_runtime_gate_pass'] and all(pr['arms'][k]['runtime_pass'] and pr['arms'][k]['delivery_pass'] for k in ('max_start','max_end')),'parking LIO gate')
    need(pn['experiment_id']=='V2-P1-06-C3-A' and pn['normalization_pass'] and pn['reference_isolation_pass'] and pn['contract_key']=='0fc02b6321014b06c1737cd80517fb7e62213193a134918037d72bffc59c4edd' and pp['input_manifest']['contract_key']==pn['contract_key'],'parking data contract')
    need(pc['experiment_id']=='V2-P1-06-C3-C' and pc['audit_complete'] and all(pc['conditional_comparison_available'][k] for k in ('max_start','max_end')) and px['experiment_id']=='V2-P1-06-C3-D1' and px['audit_complete'],'parking reference/coordinate evidence')
    need(tr['experiment_id']=='V2-P1-06-C4-C-R' and tr['qualification_pass'] and all(tr['arms'][k]['runtime_pass'] and tr['arms'][k]['delivery_pass'] for k in ('max_start','max_end')),'transition LIO gate')
    need(tn['normalization_pass'] and tn['reference_isolation_pass'] and tn['contract_key']=='d461bb0908f9ecd4c78941395f1402f66b52834cd23304d5c0df041842b37e92' and tp['input_manifest']['contract_key']==tn['contract_key'] and ts['experiment_id']=='V2-P1-06-C4-A' and ts['payload_decode_pass'],'transition contract')
    need(tq['experiment_id']=='V2-P1-06-C4-D1' and tq['reference_audit_complete'] and tq['runtime_pass'] and all(tq['primary_tracks_available'][k] for k in ('max_start','max_end')) and ta['distinct_quaternion_rows']==1,'transition reference diagnostic')
    need(not any(x['promotion'] for x in (pr,pn,pc,px,tr,tn,ts,tq)) and not any(x['header_origin_confirmed'] for x in (pr,tr)) and not any(x['gnss_observation_qualified'] for x in (pc,px,tr,ts,tq)) and not pc['independent_accuracy_evaluated'] and not tq['independent_accuracy'] and not ta['independence_confirmed'],'qualification scope drift')
    for key,norm in [('parking_runtime',pn),('transition_runtime',tn)]:
        cv=q(key,'normalization/conversion.json')
        need(cv['semantic_readback_equal'] and cv['source_ordered_sha256']==cv['readback_ordered_sha256'],'normalized wire semantics')
    flags=dict(normalized=True,lio_runtime=True,conditional_reference=True,clock_qualified=False,independent_reference=False,gnss_qualified=False,prior_map_qualified=False,map_enu_qualified=False,fusion_a_qualified=False,fusion_b_qualified=False,fusion_c_qualified=False)
    def case(seq,key,norm,ref,blocks,keys,counts):
        return dict(dataset='fpv2',sequence=seq,contract_key=key,provider='gdrive-rclone',normalization_profile=norm,capabilities=dict(flags),observed_counts=counts,replay_rate=1.0,timing_policies=['max_start','max_end'],timing_policy_selected=False,reference_scope=ref,unresolved=blocks,evidence={k:r['artifacts'][k] for k in keys},executable=False)
    p=case('ugv_parking02',pn['contract_key'],'fpv2-ros1-lio-candidate-v1','conditional INS; not independent for GNSS fusion',['header origin','reference frame and independence','GNSS antenna lever-arm and quality semantics','map coverage and registration'],('parking_runtime','parking_reference','parking_coordinates'),pn['counts'])
    t=case('ugv_transition01',tn['contract_key'],'fpv2-ros1-lio-transition-candidate-v1','conditional position-only reference; quaternion constant',['header origin','reference units/frame/clock/independence','GNSS spatial consistency and antenna lever-arm','map coverage and registration'],('transition_semantics','transition_runtime','transition_reference'),tn['counts'])
    t['conditional_reference_diagnostic']=dict(grid_count=ta['primary_20s']['grid_count'],common_valid=ta['primary_20s']['common_valid'],heldout_residual_rms_m={k:v['held_out_position_residual_m']['rmse'] for k,v in ta['primary_20s']['tracks'].items()},scope=ta['primary_20s']['scope'])
    return dict(schema_version=1,experiment_id=r['experiment_id'],cases=[p,t],promotion=False,executable_catalog=False)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);x=ap.parse_args();r=read(REQ);out=x.out;out.mkdir(parents=True,exist_ok=True)
    need(r['experiment_id']=='V2-P1-06-C5-A' and not r['promotion'] and not r['executable_catalog'] and len(r['artifacts'])==6,'request scope')
    with tempfile.TemporaryDirectory(prefix='fpv2-capabilities-') as td,contextlib.ExitStack() as stack:
        a={}
        for k,s in r['artifacts'].items():
            p=Path(td)/(str(s['id'])+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],s['id'],p,s['digest']);a[k]=stack.enter_context(zipfile.ZipFile(p))
        result=derive(a,r)
    need(result==read(HERE/'capability-registry-candidate.json'),'committed capability candidate differs from verified evidence')
    write(out/'capability-registry.json',result)
    views={k:preview(result['cases'],k) for k in REQUIREMENTS}
    need(views['lio_runtime']['eligible_count']==2 and views['conditional_position_diagnostic']['eligible_count']==2 and all(v['eligible_count']==0 for k,v in views.items() if k not in ('lio_runtime','conditional_position_diagnostic')),'invalid candidate admission')
    write(out/'evaluation.json',views);write(out/'resolved-plan.json',r);write(out/'qualification.json',dict(experiment_id=r['experiment_id'],capability_preview_pass=True,eligible_runtime_candidates=2,eligible_conditional_reference_candidates=2,eligible_independent_accuracy_candidates=0,eligible_fusion_candidates=0,executable_catalog=False,promotion=False))
if __name__=='__main__':main()
