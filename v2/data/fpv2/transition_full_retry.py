"""Retry only failed max_start arm; reference and retained arm remain evaluator-private."""
import argparse,json,tempfile,zipfile
from pathlib import Path
import numpy as np
import transition_full as f
from consumer_audit import read,write,need,digest
REQ=Path(__file__).with_name('c4c-retry-request.json')
PRIVATE=Path('transition-c4c-prior')
def validate(r):
    need(r==dict(experiment_id='V2-P1-06-C4-C-R',prior_run=50785734316,
        compact=dict(id=17436490055,digest='sha256:94c814a97114ba1fdda7ebad70af2f951378a84d3ceb5e7224e5a227e0a5ddb4'),
        raw=dict(id=17435796569,digest='sha256:94cc2c9cf46fb9b8af8b6e897a09891f4e6d832ff6ab7fcc58f035d91d92d589'),
        rerun_policy='max_start',reuse_policy='max_end',wait_for_all_acked_ms=10000,promotion=False),'C4-C-R lock')
def preflight(r):
    old=read(f.REQ);f.preflight(old)
    with tempfile.TemporaryDirectory() as td:
        with zipfile.ZipFile(f.normal.c.fetch_zip(r['compact'],Path(td))) as c,zipfile.ZipFile(f.normal.c.fetch_zip(r['raw'],Path(td))) as z:
            def get(n):return json.loads(f.ref.member(c,n))
            q=get('replay/qualification.json');p=get('replay/resolved-plan.json')
            need(q['experiment_id']==old['experiment_id'] and not q['qualification_pass'] and q['arms']['max_end']['runtime_pass'] and not q['arms']['max_start']['runtime_pass'] and p['request']==old,'prior arm gates')
            PRIVATE.mkdir(mode=0o700);PRIVATE.chmod(0o700)
            for k,n in old['delivery_counts'].items():
                b=f.ref.member(z,'replay/expected_'+k+'.stamps');v=f.ref.stamps(b)
                need(len(v)==n and f.rel.seq_digest(v)==p['expected_delivery'][k]['sha256'],'prior delivery lock')
                need(f.ref.member(z,'replay/max_end/'+k+'.stamps')==b,'retained arm receipt')
                start=f.ref.stamps(f.ref.member(z,'replay/max_start/'+k+'.stamps'))
                need(start==(v if k=='imu' else v[:-2]),'failure is not exact final two scans')
            b=f.ref.member(z,'replay/max_end/trajectory.tum');need(len(f.ref.parse_tum(b)[0])==q['arms']['max_end']['poses'],'retained trajectory count')
            (PRIVATE/'max_end.tum').write_bytes(b)
            write(PRIVATE/'prior.json',dict(request=r,arm=q['arms']['max_end'],plan=p,trajectory_sha256=digest(PRIVATE/'max_end.tum')))
            write(f.OUT/'retained-arm-lock.json',dict(request=r,expected_delivery=p['expected_delivery'],input_manifest=p['input_manifest'],configs=p['configs'],qos_sha256=p['qos_sha256'],trajectory_sha256=digest(PRIVATE/'max_end.tum')))
def conditions(p,old):
    # SQLite container bytes may differ; normalization independently locks the ordered payload identity.
    a,b=p['input_manifest'],old['input_manifest']
    return all(p[k]==old[k] for k in ('expected_delivery','configs','qos_sha256')) and all(a[k]==b[k] for k in ('dataset','sequence','contract_key','observation','roles','topic_inventory')) and a['files']['calibration.json']==b['files']['calibration.json']
def prepare(r):
    f.prepare(read(f.REQ))
    p=read(f.OUT/'resolved-plan.json');lock=read(f.OUT/'retained-arm-lock.json')
    need(conditions(p,lock),'C4-C input/config changed')
    p['retry_request']=r;write(f.OUT/'resolved-plan.json',p)
def evaluate(r):
    old=read(f.REQ);base,m,lock=f.check(old);p=read(f.OUT/'resolved-plan.json');prior=read(PRIVATE/'prior.json')
    need(p['retry_request']==r and p['input_manifest']==m and digest(f.OUT/'sensor_qos.yaml')==p['qos_sha256'],'new plan/QoS identity')
    need(conditions(p,prior['plan']),'retained condition mismatch')
    need(digest(PRIVATE/'max_end.tum')==prior['trajectory_sha256'],'retained trajectory lock')
    vals={}
    for k,v in p['expected_delivery'].items():
        a,e=f.rel.read_stamps(f.OUT/f'expected_{k}.stamps');need(not e and len(a)==v['count'] and f.rel.seq_digest(a)==v['sha256'],'expected callback lock');vals[k]=a
    d=f.OUT/'max_start';need(digest(d/'super_lio.yaml')==lock['config_sha256']['max_start'],'config changed')
    try:a=f.metrics(d,'max_start',vals,dict(lidar_topic=base['roles']['lidar'],imu_topic=base['roles']['imu']))
    except (OSError,ValueError,KeyError) as ex:a=dict(runtime_pass=False,failure_type=type(ex).__name__)
    write(d/'sensor_delivery_audit.json',a)
    good=a['runtime_pass'];pair=f.rel.paired_trajectory(d/'trajectory.tum',PRIVATE/'max_end.tum') if good else None
    write(f.OUT/'qualification.json',dict(experiment_id=r['experiment_id'],qualification_pass=good,arms=dict(max_start=a,max_end=prior['arm']),arm_provenance=dict(max_start='current run',max_end=r['prior_run']),pair=pair,wait_for_all_acked_ms=r['wait_for_all_acked_ms'],header_origin_confirmed=False,gnss_observation_qualified=False,executable_catalog=False,promotion=False))
    need(good,'retry full runtime not qualified')
def reference(r):
    # Runs even if max_start gate fails, provided normalization + retained evidence exist.
    old=read(f.REQ);prior=read(PRIVATE/'prior.json');lock=read(f.PRIVATE/'prior-input-lock.json')
    p=Path('transition-work/store')/old['contract_key']/'reference/position_candidate.tum'
    need(digest(p)==lock['reference_sha256'] and digest(PRIVATE/'max_end.tum')==prior['trajectory_sha256'],'reference or retained pose lock')
    t,x=f.ref.parse_tum(p.read_bytes());tracks={'max_end':f.ref.parse_tum((PRIVATE/'max_end.tum').read_bytes())}
    q=f.OUT/'qualification.json'
    if q.exists() and read(q)['qualification_pass']:tracks['max_start']=f.ref.parse_tum((f.OUT/'max_start/trajectory.tum').read_bytes())
    params=dict(comparison_grid_ns=100000000,prefix_alignment_ns=20000000000,max_interpolation_gap_ns=300000000,displacement_interval_ns=5000000000,min_secondary_singular_ratio=.01)
    comparisons={}
    for k,v in tracks.items():
        try:comparisons[k]=f.ref.compare((t,x),{k:v},params)
        except ValueError:comparisons[k]=dict(available=False,reason='reference coverage or fit rank insufficient')
    write(f.OUT/'reference-audit.json',dict(experiment_id=r['experiment_id'],retained_run=r['prior_run'],rows=len(t),reference_path_length_numeric=float(np.linalg.norm(np.diff(x,axis=0),axis=1).sum()),conditional_comparison=comparisons,reference_units_confirmed=False,reference_frame_confirmed=False,clock_confirmed=False,independence_confirmed=False,reference_pose_qualified=False,independent_accuracy_evaluated=False,promotion=False))
def main():
    a=argparse.ArgumentParser();a.add_argument('stage',choices=['preflight','prepare','evaluate','reference']);x=a.parse_args()
    r=read(REQ);validate(r);globals()[x.stage](r)
if __name__=='__main__':main()
