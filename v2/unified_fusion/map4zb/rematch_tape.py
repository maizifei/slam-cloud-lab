"""Merge freshly rematched pose CDR with exact locked original non-map CDR.
Replay/sensor/factor audit remains the existing Map4W independent verifier.
"""
import sys,shutil,copy
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
import joint_tapes as jt
from joint_tapes import p,read,write,sha,I,L,G,A,M
sys.path.insert(0,str(H.parent/'map4wr1'))
from tapes import write_exact_bag
import canonical_cdr as cdr
def prepare(tapes,match,out):
    import rosbag2_py as rb
    src=tapes/'J050';r=read(match/'report.json');c=jt.contract();plan=read(src/'map-plan.json');source=read(src/'source.json');old=read(src/'input.json')
    raw=list(p.rows(src/'bag'));assert p.fingerprint(raw)==old and p.compact(old)==read(tapes/'prepare-report.json')['bags']['J050']
    assert r['stage']=='Map-4Z-B-fresh-rematch' and r['source_map_sha256']==plan['map_sha256']==c['source_map_sha256'] and r['feedback_only_past_delivered_match'] and not r['postapproval_archived_match_pose_used']
    selected=r['map_rows'];assert len(selected)==r['published']>0 and [x['source_ns'] for x in selected]==sorted(set(x['source_ns'] for x in selected))
    plan.update(clean_map_count=len(selected),map_rows=selected,dense_feedback_shadow_sha256=sha(match/'report.json'),map_observations_inside_largest_fixed_gap=r['inside_longest_fixed_gap'],rematched_schedule=r['policy'])
    new=cdr.dense_rows(plan);anchor=[x for x in raw if x[0]==A];assert p.fingerprint(anchor)[A]==old[A]
    out.mkdir(parents=True,exist_ok=True);d=out/'arm';d.mkdir()
    cdr.verify_ros(anchor+new,plan,out/'map-cdr-semantic.json')
    topics=(I,L,G,A,M);data=sorted([x for x in raw if x[0]!=M]+new,key=lambda x:(x[1],topics.index(x[0])))
    actual=write_exact_bag(rb,d/'bag',topics,data);q=p.fingerprint(actual);assert all(q[k]==old[k] for k in old if k!=M)
    for k in ('common-input.json','plan.json','lio-roster.json','core.yaml','qos.yaml','adapter.yaml','georef.json'):shutil.copyfile(src/k,d/k)
    source['map_rows']=selected;write(d/'source.json',source);write(d/'input.json',q);write(d/'map-plan.json',plan)
    write(d/'dense-source.json',dict(shadow_sha256=plan['dense_feedback_shadow_sha256'],map_fingerprint=p.compact(q)[M],map_count=len(selected),inside_longest_fixed_gap=r['inside_longest_fixed_gap'],source_map_sha256=c['source_map_sha256'],exact_prior_anchor=True,rematched_schedule=r['policy'],formal_accuracy=False,promotion=False))
    write(out/'prepare-report.json',dict(stage='Map-4Z-B-rematched-tape',policy=r['policy'],map_count=len(selected),same_nonmap_CDR_exact=True,source_match_report_sha256=sha(match/'report.json'),contract_sha256=sha(H.parent/'map4w/CONTRACT.json'),bags={'J050':p.compact(q)},promotion=False))
def audit(root,out):
    original=jt.contract;c=original();new=copy.deepcopy(c);new['gnss_sigma_floor_m']=[x*4 for x in c['gnss_sigma_floor_m']];jt.contract=lambda:new
    jt.audit(root,out)
    r=read(out/'report.json');q=read(root/'input.json');assert r['arm']=='J050' and len(r['GNSS_submit_epochs_ns'])==2810 and r['actual_factors']['LioAbsolute']==8624
    submitted=r['map_count'];input_count=q[M]['count'];assert 0<submitted<=input_count
    r.update(gnss_sigma_floor_scale=4,gnss_sigma_floor_enu_m=new['gnss_sigma_floor_m'],map_input_count=input_count,map_actual_acceptance_rate=submitted/input_count,diagnostic_profile_only=True,rematched_schedule=read(root/'map-plan.json')['rematched_schedule'],actual_live_ros=False,hf_feedback=False)
    write(out/'report.json',r)
if __name__=='__main__':
    m,*p0=sys.argv[1:];(prepare if m=='prepare' else audit)(*map(Path,p0))
