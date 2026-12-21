"""Full map replay with frozen R2 field-level identity and persistent endpoint barrier."""
import argparse,os,sys
from pathlib import Path
import full,a1
from native import read,write,require,digest,check_input
HERE=Path(__file__).resolve().parent
REQUEST=HERE/'a1-full-r4-request.json'
LOCK=HERE/'rtk-semantic-lock-r4.json'
OUT=Path('evidence/v2-map-full-r4')
a1.OUT=full.OUT=OUT
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A1-F-R4',verification='r2-semantic-lock-exact-int64',prior_attempt=50727561211,prior_artifact=17407542942,base=read(full.REQUEST)),'unsupported request')
    p=full.resolve(r['base'])
    p.update(experiment_id=r['experiment_id'],verification=r['verification'],prior_attempt=r['prior_attempt'],prior_artifact=r['prior_artifact'],historical_a1r_container_sha256=p.pop('sensor_db_sha256'),historical_a1r_logical_identity='not available',semantic_lock_sha256=digest(LOCK))
    return p
def exact_logical(logical):
    # JSON numbers in external JavaScript clients may have lost >2**53 precision.
    # Actual ROS snapshot MUST contain Python exact integer timestamps.
    import copy
    result=copy.deepcopy(logical)
    for row in result['topics'].values():
        for field in ('first_record_ns','last_record_ns'):
            require(type(row[field]) is int, 'snapshot timestamp is not an exact integer')
            row[field]=str(row[field])
    return result
def verify(plan,snapshot,files):
    ref=read(LOCK)
    require(digest(LOCK)==plan['semantic_lock_sha256'] and ref['run_id']==50721681854 and ref['artifact_id']==17406940500,'semantic lock changed')
    require(snapshot['version']==ref['version'] and snapshot['metadata_sha256']==ref['metadata_sha256'] and exact_logical(snapshot['logical'])==ref['logical'],'current fields do not match exact R2 lock')
    require(snapshot['file_sha256']==files['sensors/converted_0.db3'] and snapshot['metadata_sha256']==files['sensors/metadata.yaml'],'current DB not audited')
    return dict(semantic_equal=True,prior_run=ref['run_id'],prior_artifact=ref['artifact_id'],lock_sha256=plan['semantic_lock_sha256'],current=snapshot)
def prepare(plan):
    d=Path('dataset-work/data-evidence');snap=read(d/'current-logical.json')
    receipt=verify(plan,snap,read(Path('dataset-work/bundle/bundle-manifest.json'))['files'])
    write(d/'bag_audit.json',receipt)
    a1.prepare(plan)
    require(verify(plan,receipt['current'],check_input(Path('runner-input'))['files'])==receipt,'prepared sensor changed')
    require(digest(a1.MAP_STORE/'historical_c.tum')==plan['historical_sha256'],'historical C changed')
def evaluate(plan):
    r=read(OUT/'data-evidence/bag_audit.json')
    require(verify(plan,r['current'],check_input(Path('runner-input'))['files'])==r,'post-replay input mismatch')
    full.evaluate(dict(plan,sensor_db_sha256=r['current']['file_sha256']))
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

