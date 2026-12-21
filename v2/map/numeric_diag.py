"""Short controlled perturbation experiment. Never admits profile B or HF."""
import argparse, math, os, re
from pathlib import Path
import a1, full_r5 as r5, full_r4 as base, startup_diag as d
from native import read,write,require,digest,check_input
HERE=Path(__file__).resolve().parent
OUT=Path('evidence/v2-map-numeric-d2')
REQ=HERE/'a1-numeric-diag-request.json'
ARMS={'baseline1':0.,'baseline2':0.,'plus_x':.00002,'minus_x':-.00002,'serial':0.}
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A1-D2',base_request='a1-full-r5-request.json',prior_run=50750823021,prior_artifact=17419345223,prior_artifact_sha256='cbc32462af6a7e8080e857d338a47ae8e02f13b3c842aa1a12d618c526b33596',duration_s=60,arms=ARMS,rate=1.,promotion=False,gnss_replayed=False,hf_launched=False),'numeric request changed')
    p=r5.resolve(read(r5.REQ));p.update(r);return p
def perturb_audit(log,expected,serial):
    matches=re.findall(r'MAP_DIAG_PERTURB requested=([^ ]+) applied=([^ ]+) p=',log)
    if len(matches)!=1:return dict(pass_=False,records=len(matches))
    req,applied=map(float,matches[0])
    ok=math.isfinite(applied) and req==expected and abs(applied-expected)<=max(1e-6,abs(expected)*.1) and ('MAP_DIAG_SERIAL max_allowed_parallelism=1' in log)==serial
    return dict(pass_=ok,requested=req,applied=applied,serial=serial)
def evaluate(p):
    inp=check_input(Path('runner-input'));r=read(OUT/'data-evidence/bag_audit.json')
    require(base.verify(p,r['current'],inp['files'])==r,'post replay sensor lock')
    require(digest(a1.MAP_PATH)==p['map_sha256'] and digest(a1.MAP_INPUT/'localization.yaml')==p['localization_config_sha256'] and digest(a1.MAP_STORE/'historical_c.tum')==p['historical_sha256'],'map config lock')
    manifest=read(OUT/'expected_receipt_manifest.json');expect={}
    for k in ('imu','lidar'):
        v,bad=d.parse(OUT/f'expected_{k}.stamps')
        prior,bad1=d.parse(r5.D1/f'expected_{k}.stamps')
        require(not bad and not bad1 and d.seqsha(v)==manifest['sha256'][k] and len(v)==manifest['counts'][k] and prior[:len(v)]==v,'D1 exact input prefix')
        expect[k]=v
    start=int(manifest['start_ns'])/1e9;end=int(manifest['end_ns'])/1e9
    ref=[x for x in a1.trajectory(r5.D1/'trajectory.tum') if start<=x[0]<=end]
    trials={};tracks={}
    for arm,dx in ARMS.items():
        root=OUT/arm;log=(root/'localization.log').read_text(errors='replace') if (root/'localization.log').is_file() else ''
        receipts={k:d.receipt(v,*d.parse(root/f'{k}.stamps')) for k,v in expect.items()}
        graph=read(root/'qualification.json') if (root/'qualification.json').is_file() else {}
        q=bool(graph.get('qualification_pass')) and all(any(e['name']=='super_lio' and e['reliability']=='1' for e in graph.get('sensor_subscriptions',{}).get(t,[])) for t in d.TOPICS)
        trial=dict(delivery=receipts,delivery_pass=all(x['exact_ordered_match'] for x in receipts.values()),qos_pass=q,perturbation=perturb_audit(log,dx,arm=='serial'),observations=d.obs_metrics(log),runtime_pass=False,short_reference_screen_pass=False)
        trial['icp_attempts']=[line.split('MAP_DIAG_ICP ',1)[1].split(' init_guess=')[0] for line in log.splitlines() if 'MAP_DIAG_ICP ' in line][:20]
        trial['init_windows']=[line.split('MAP_DIAG_INIT_FRAME ',1)[1] for line in log.splitlines() if 'MAP_DIAG_INIT_FRAME ' in line][:120]
        try:
            track=a1.trajectory(root/'localization_imu.tum');trial['stats']=a1.stats(track)
            trial['vs_d1']=a1.compare(track,ref);trial['d1_vs_arm']=a1.compare(ref,track)
            trial['runtime_pass']=int((root/'exit-code.txt').read_text())==0 and len(track)>1
            trial['short_reference_screen_pass']=all(x['pairs']>=.95*len(ref) and x['rmse_m'] is not None and x['rmse_m']<=.2 for x in (trial['vs_d1'],trial['d1_vs_arm'])) and trial['observations'].get('zero_constraint_frames')==0
            tracks[arm]=track
        except (ValueError,OSError,KeyError) as e:trial['failure']=str(e)
        trial['controlled_trial_valid']=trial['delivery_pass'] and q and trial['perturbation']['pass_'] and trial['runtime_pass'] and trial['observations'].get('iteration_records',0)>0
        trials[arm]=trial;write(root/'sensor_delivery_audit.json',trial)
    comparisons={}
    for arm,t in tracks.items():
        if 'baseline1' in tracks:
            comparisons[arm]=dict(forward=a1.compare(tracks['baseline1'],t),reverse=a1.compare(t,tracks['baseline1']))
    good=all(t['controlled_trial_valid'] for t in trials.values())
    write(OUT/'repeatability.json',dict(experiment_id=p['experiment_id'],scope='short sensitivity only; D1 is historical trajectory not GT; no algorithm promotion',trials=trials,comparisons=comparisons,reference_samples=len(ref),diagnostic_complete=good,promotion=False))
    write(OUT/'gate.json',dict(diagnostic_complete=good,full_map_repeatability_pass=False,map_hf_precision_pass=False,profile_b_qualified=False,promotion=False))
    require(good,'incomplete controlled trial; inspect transport or runtime')
def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['plan','recover','prepare','expected','evaluate']);a=ap.parse_args();p=resolve(read(REQ))
    r5.OUT=base.OUT=a1.OUT=d.OUT=OUT
    if a.action=='plan':
        write(OUT/'resolved-plan.json',p)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+p['contract_key']+'\nsnapshot='+p['decoder_snapshot']+'\n')
    elif a.action=='recover':r5.recover(p)
    elif a.action=='prepare':base.prepare(p)
    elif a.action=='expected':d.expected(p)
    else:evaluate(p)
if __name__=='__main__':main()
