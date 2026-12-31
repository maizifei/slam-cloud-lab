"""Generate and verify one actual full M ROS bag; fork CDR for two feedback arms.
No HF input/threshold change, no query-reference trajectory in prepare/replay.
"""
import json,hashlib,shutil,sys
from pathlib import Path
import yaml
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4m'))
from m_full import prepare as prep,live,p,h
# m_full exposes live.replay as the CLI, not a direct replay symbol.
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
MAN='M-SHARED.json'
def files(root):return {x.relative_to(root).as_posix():sha(x) for x in sorted(root.rglob('*')) if x.is_file() and x.name!=MAN}
def prepare(shared,native,baseline,boot,prior,out):
    prep(shared,native,baseline,boot,out)
    q=read(out/'bag-input.json');a=prior/'arm';old=read(a/'bag-input.json')
    assert p.fingerprint(p.rows(out/'bag'))==q
    assert all(q[n]==old[n] for n in (live.IMU,live.LIO))
    assert all(q[n]['header_ns']==old[n]['header_ns'] for n in q)
    for n in ('roster.json','anchor-plan.json','fixed-binding.json','core.yaml','shared-tape.json','lio-roster.json','source-plan.json'):
        assert sha(out/n)==sha(a/n),(n,'preparation differs from locked Map-4M')
    z=dict(stage='Map-4N-D07-M-full-shared',dataset='D07',topics=p.compact(q),same_prior_IMU_LIO_CDR=True,
        prior_all_topic_CDR_equal={k:q[k]==old[k] for k in q},source_scan_roster_exact=True,anchor_exact=True,
        serialize_anchor_scan_once=True,raw_sensor_CDR_reused=True,one_time_reference_derived_prior=True,reference_trajectory_absent=True,
        map_pose_not_in_bag=True,formal_accuracy=False,promotion=False,files=files(out))
    write(out/MAN,z);print(json.dumps({k:v for k,v in z.items() if k!='files'},indent=2));verify(out)
def verify(root):
    z=read(root/MAN);assert z['stage']=='Map-4N-D07-M-full-shared' and z['files']==files(root)
    q=p.fingerprint(p.rows(root/'bag'));assert q==read(root/'bag-input.json') and p.compact(q)==z['topics'] and set(q)==set(live.SPECS)
    return z
def select(root,mode,out):
    assert mode in ('ack-then-hf','hf-always');z=verify(root)
    shutil.copytree(root,out);cfg=yaml.safe_load((out/'adapter.yaml').read_text())
    cfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=str((out/'run').resolve())
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));write(out/'feedback-mode.json',dict(mode=mode))
    write(out/'feedback-arm.json',dict(mode=mode,shared_manifest_sha256=sha(out/MAN),only_feedback_policy_changed=True))
    # All input bag member bytes, prior binding and source tables are unchanged.
    assert all(sha(out/k)==v for k,v in z['files'].items() if k not in ('adapter.yaml','feedback-mode.json'))
    assert p.fingerprint(p.rows(out/'bag'))==read(out/'bag-input.json')
def replay(out):live.replay(out)
def audit(out):
    from mechanism import map_run
    z=read(out/MAN);mode=read(out/'feedback-mode.json')['mode']
    assert mode==read(out/'feedback-arm.json')['mode']
    assert all(sha(out/k)==v for k,v in z['files'].items() if k not in ('adapter.yaml','feedback-mode.json'))
    assert p.fingerprint(p.rows(out/'bag'))==read(out/'bag-input.json')
    r,_=map_run(out,out/'mechanism-audit');r['shared_M_tape_sha256']=sha(out/MAN);r['feedback_mode']=mode
    write(out/'mechanism-audit/report.json',r)
if __name__=='__main__':
    m,*a=sys.argv[1:]
    if m=='select':select(Path(a[0]),a[1],Path(a[2]))
    else:{'prepare':prepare,'replay':replay,'audit':audit}[m](*map(Path,a))
