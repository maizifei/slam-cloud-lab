"""A1-F: full original-speed standalone map repeatability, no GNSS/HF/GT."""
import argparse,math,os
from pathlib import Path
import a1
from native import read,write,require,digest,check_input
HERE=Path(__file__).resolve().parent
REQUEST=HERE/'a1-full-request.json'
OUT=Path('evidence/v2-map-full')
a1.OUT=OUT
def resolve(r):
    retry=read(a1.RETRY_REQUEST);expected=dict(retry,experiment_id='V2-P1-07-A1-F',profile='standalone_map_full_repeatability',duration_s=None,short_run=50712608443,short_artifact=17400849431,localizer_sha256='8f9157b451ff3a957815bac24f77d47d841577f25c25a20b86c9ab0ad9a23a6d',sensor_db_sha256='5bd2450fe5903c0cac525eaf44fe8e94539a30e3d2417c119eba394bdfc1f444',historical_sha256='18f82b89fe7c73448c41aa10606a590bc0b7df3a37d397ec08e42cd7fa8bb4bc',historical_samples=5843)
    require(r==expected,'unsupported full map request')
    previous=a1.resolve(retry)
    return dict(r,decoder_snapshot=previous['decoder_snapshot'],contract_key=previous['contract_key'],gnss_replayed=False,hf_launched=False,full_qualification=False)
def prepare(plan):
    a1.prepare(plan)
    m=check_input(Path('runner-input'))
    require(m['files']['sensors/converted_0.db3']==plan['sensor_db_sha256'],'A1-R sensor DB differs')
    require(digest(a1.MAP_STORE/'historical_c.tum')==plan['historical_sha256'],'historical C changed')
def full_stats(rows):
    return dict(a1.stats(rows),gap_max_s=max(b[0]-a[0] for a,b in zip(rows,rows[1:])))
def full_gate(r,c):
    s=r['stats'];x=r['vs_historical_c'];reverse=r['historical_c_vs_run'];expected=len(c)
    return bool(r['runtime_exit']==0 and expected==5843 and s['samples']>=.95*expected and x['pairs']>=.95*expected and reverse['pairs']>=.95*expected and all(t['rmse_m'] is not None and t['rmse_m']<=.20 for t in (x,reverse)) and abs(s['start']-c[0][0])<=.5 and abs(s['end']-c[-1][0])<=.5 and s['max_norm_m']<1000 and s['max_step_m']<=2. and s['gap_max_s']<=1.)
def evaluate(plan):
    m=check_input(Path('runner-input'));require(m['files']['sensors/converted_0.db3']==plan['sensor_db_sha256'],'data changed')
    require(digest(a1.MAP_PATH)==plan['map_sha256'] and digest(a1.MAP_INPUT/'localization.yaml')==plan['localization_config_sha256'],'input changed')
    require(digest(a1.MAP_STORE/'historical_c.tum')==plan['historical_sha256'],'historical changed')
    start=min(t['first_record_ns'] for t in m['topic_inventory'].values())/1e9;end=max(t['last_record_ns'] for t in m['topic_inventory'].values())/1e9
    c=a1.trajectory(a1.MAP_STORE/'historical_c.tum');require(len(c)==plan['historical_samples'],'historical size changed')
    result=dict(experiment_id=plan['experiment_id'],scope='full standalone map repeatability; historical C not GT',requested_start_s=start,requested_end_s=end,historical_samples=len(c),runs=[],pair=None,pair_reverse=None,qualification_pass=False,profile_b_qualified=False,promotion=False,gnss_replayed=False,hf_launched=False)
    arms=[]
    for i in (1,2):
        out=OUT/f'r{i}';r=dict(id=f'r{i}',full_repeatability_pass=False)
        try:
            r['runtime_exit']=int((out/'exit-code.txt').read_text())
            p=out/'localization_imu.tum';a=a1.trajectory(p);r.update(trajectory_sha256=digest(p),stats=full_stats(a),vs_historical_c=a1.compare(a,c),historical_c_vs_run=a1.compare(c,a))
            r['full_repeatability_pass']=full_gate(r,c);arms.append(a)
        except (OSError,ValueError) as e:r['failure']=str(e)
        result['runs'].append(r)
    if len(arms)==2:
        result['pair']=a1.compare(*arms);result['pair_reverse']=a1.compare(*arms[::-1])
    result['qualification_pass']=bool(all(x['full_repeatability_pass'] for x in result['runs']) and all(x and x['pairs']>=.95*len(c) and x['rmse_m'] is not None and x['rmse_m']<=.20 for x in (result['pair'],result['pair_reverse'])))
    write(OUT/'repeatability.json',result);write(OUT/'gate.json',dict(full_map_repeatability_pass=result['qualification_pass'],map_hf_precision_pass=False,profile_b_qualified=False,promotion=False))
    require(result['qualification_pass'],'full map repeatability failed; see evidence')
def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['plan','recover','prepare','evaluate']);x=p.parse_args();plan=resolve(read(REQUEST))
    if x.action=='plan':
        write(OUT/'resolved-plan.json',plan)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+plan['contract_key']+'\nsnapshot='+plan['decoder_snapshot']+'\n')
    elif x.action=='recover':a1.recover_map(plan)
    elif x.action=='prepare':prepare(plan)
    else:evaluate(plan)
if __name__=='__main__':main()
