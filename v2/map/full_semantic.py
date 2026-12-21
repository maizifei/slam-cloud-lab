"""Retry full qualification with two independently decoded semantic bags.
Historic container SHA is provenance only; no historic logical fingerprint exists.
"""
import argparse,os,sys
from pathlib import Path
import full,a1
from native import read,write,require,digest,check_input
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'data/integrity'))
from bag_semantic import compare
REQUEST=HERE/'a1-full-semantic-request.json'
OUT=Path('evidence/v2-map-full-r2')
a1.OUT=full.OUT=OUT
def resolve(r):
    require(r==dict(experiment_id='V2-P1-07-A1-F-R2',verification='two-independent-normalizations-ros2-rtk-semantic-v2',failed_run=50719378193,failed_artifact=17403684973,base=read(full.REQUEST)),'unsupported full retry')
    p=full.resolve(r['base'])
    p.update(experiment_id=r['experiment_id'],verification=r['verification'],failed_run=r['failed_run'],failed_artifact=r['failed_artifact'],historical_a1r_container_sha256=p.pop('sensor_db_sha256'),historical_a1r_logical_identity='not available')
    return p
def verified_receipt(plan,path,files):
    receipt=read(path)
    require(receipt==compare(receipt['first'],receipt['second']) and receipt['logical_equal'],'independent logical mismatch')
    require(receipt['second']['file_sha256']==files['sensors/converted_0.db3'],'current container not audited')
    require(receipt['second']['metadata_sha256']==files['sensors/metadata.yaml'],'current metadata not audited')
    return receipt
def prepare(plan):
    verified_receipt(plan,Path('dataset-work/data-evidence/bag_audit.json'),read(Path('dataset-work/bundle/bundle-manifest.json'))['files'])
    a1.prepare(plan)
    verified_receipt(plan,OUT/'data-evidence/bag_audit.json',check_input(Path('runner-input'))['files'])
    require(digest(a1.MAP_STORE/'historical_c.tum')==plan['historical_sha256'],'historical C changed')
def evaluate(plan):
    m=check_input(Path('runner-input'))
    receipt=verified_receipt(plan,OUT/'data-evidence/bag_audit.json',m['files'])
    # Keep exact current-container post-run check, and all original trajectory gates.
    full.evaluate(dict(plan,sensor_db_sha256=receipt['second']['file_sha256']))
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


