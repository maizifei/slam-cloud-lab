"""Direct C1 source inputs, without the legacy chain of map experiment artifacts.

A new data-contract fingerprint is intentionally not substituted for an old
one. Verify both identities and prove the actual sensor/configuration/decoder
semantics match. Never restore a prior map or reference trajectory to LIO.
"""
import argparse,hashlib,json,os,pathlib,shutil,sys,tempfile,zipfile
import yaml
HERE=pathlib.Path(__file__).resolve().parent
OUT=pathlib.Path('evidence/v2-map-split-a2a')
PRIVATE=pathlib.Path('prefix-private')
REQ=HERE/'a2c0b3c1-request.json'
PRE='evidence/v2-map-split-a2a/'
sys.path.insert(0,str(HERE.parent/'runner'))
sys.path.insert(0,str(HERE.parent))
from native import case,publish,restore,check_input,verify,read,write,require,digest
from full_r4 import verify as semantic_verify
from map_checkpoint import gh_download

def sha(b):return hashlib.sha256(b).hexdigest()
def member(z,n):
    require(z.namelist().count(n)==1 and z.getinfo(n).file_size<=2*1024**2,'missing/oversize/duplicate member '+n)
    return z.read(n)
def plan(r):
    s=case('rtk-slam',r['sequence'])
    require(s['contract_key']==r['current_contract_key'],'current data contract changed: '+s['contract_key'])
    require(s['snapshot']==r['decoder_snapshot'] and s['source']['revision']==r['raw_revision'] and s['source']['eval_revision']==r['reference_revision'],'decoder and source revisions')
    require(s['sequence_lock']['sha256']==r['raw_sha256'] and s['sequence_lock']['bytes']==r['raw_bytes'] and s['sequence_lock']['counts']==[r['lidar_count'],r['imu_count'],1382],'source dataset lock')
    require(s['topics']=={'imu':'/livox/imu','lidar':'/rtk/livox_lidar','gnss':'/rtk/fixed'},'sensor topics')
    require(digest(HERE/'rtk-semantic-lock-r4.json')==r['semantic_lock_sha256'],'full semantic lock SHA')
    return dict(experiment_id=r['experiment_id'],attempt_label=r['attempt_label'],sequence=r['sequence'],contract_key=s['contract_key'],decoder_snapshot=s['snapshot'],algorithm_snapshot=r['algorithm_snapshot'],semantic_lock_sha256=r['semantic_lock_sha256'],map_sha256=r['map_sha256'],duration_s=None,sample_stride=r['sample_stride'],rate=r['rate'],prior_prefix=r['prefix'],gnss_replayed=False,hf_launched=False,promotion=False)

def prefix(zip_path,p,r,dest=PRIVATE,out=OUT):
    x=r['prefix'];require(digest(zip_path)==x['sha256'],'short source ZIP SHA')
    with zipfile.ZipFile(zip_path) as z:
        require(z.testzip() is None,'short archive CRC')
        def j(n):return json.loads(member(z,PRE+n))
        q=j('qualification.json');old=j('resolved-plan.json');g=j('gate.json');delivery=j('sensor_delivery_audit.json');source=j('source.json')
        require(q['experiment_id']==old['experiment_id']=='V2-P1-07-A2-B2-A' and q['diagnostic_complete'] and g['diagnostic_complete'] and not q['promotion'] and not g['promotion'],'qualified short source')
        require(old['contract_key']==x['contract_key']!=p['contract_key'] and p['contract_key']==r['current_contract_key'],'both exact historical/current contracts')
        fields=('semantic_lock_sha256','decoder_snapshot','algorithm_snapshot','map_sha256','sample_stride')
        require(all(old[k]==p[k] for k in fields) and old['duration_s']==60,'other frozen source provenance')
        m=j('input-manifest.json');audit=j('data-evidence/bag_audit.json')
        require(m['contract_key']==x['contract_key'] and audit['semantic_equal'] and semantic_verify(p,audit['current'],m['files'])==audit,'old full sensor semantic identity')
        require(m['files']['calibration.json']==r['calibration_sha256'],'historic calibration identity')
        raw=j('data-evidence/source-receipt.json')
        require(raw['raw_sha256']==r['raw_sha256'] and raw['raw_bytes']==r['raw_bytes'] and raw['revision']==r['raw_revision'] and raw['reference_revision']==r['reference_revision'],'historic raw source identity')
        require(delivery['transport_pass'] and all(v['exact_ordered_match'] for v in delivery['topics'].values()),'historic exact delivery')
        configs={}
        for n,k in (('mapping.yaml','mapping_config_sha256'),('sensor_qos.yaml','sensor_qos_sha256')):
            b=member(z,PRE+n);require(sha(b)==x[k],'historic '+n+' SHA');configs[n]=b
        require(source['local_mapping_mode'] and source['mapping_config_sha256']==x['mapping_config_sha256'],'historic local configuration')
        params=yaml.safe_load(configs['mapping.yaml'])['/**']['ros__parameters']
        require(not any(params[k] for k in ('lio.map.save_map','lio.relocation.update_map','lio.output.map','lio.output.dense','lio.output.robot')) and params['lio.ros.imu_topic']=='/livox/imu' and params['lio.ros.lidar_topic']=='/rtk/livox_lidar','mapping mode flags')
        files={}
        for n,k,c in (('local.txt','local_sha256',581),('imu.stamps','imu_stamps_sha256',11989),('lidar.stamps','lidar_stamps_sha256',589)):
            b=member(z,'split-private/'+n);require(sha(b)==x[k] and len(b.splitlines())==c,'historic '+n+' lock');files[n]=b
        require(j('packet-source.json')['local_pose_sha256']==x['local_sha256'],'historic receipt pose identity')
        old_build=member(z,PRE+'diagnostic-binary-sha256.txt').decode().splitlines()
        expected={l.split()[1]:l.split()[0] for l in old_build}
        require(expected['map-diag-install/super_lio/lib/super_lio/super_lio_node']==x['diagnostic_binary_sha256'],'historic binary identity')
    dest.mkdir(mode=0o700,exist_ok=False);dest.chmod(0o700)
    out.mkdir(parents=True,exist_ok=True)
    for n,b in files.items():(dest/n).write_bytes(b)
    for n,b in configs.items():(out/n).write_bytes(b);(out/n).chmod(0o444)
    write(dest/'raw-source-receipt.json',raw)
    write(dest/'prior-build.json',expected)
    receipt=dict(experiment_id=r['experiment_id'],attempt_label=r['attempt_label'],artifact_id=x['artifact_id'],archive_sha256=x['sha256'],historical_contract_key=x['contract_key'],current_contract_key=p['contract_key'],contract_keys_equal=False,semantic_lock_exact=True,matched_identity_fields=list(fields),raw_source_sha256=raw['raw_sha256'],calibration_sha256=r['calibration_sha256'],mapping_config_sha256=x['mapping_config_sha256'],sensor_qos_sha256=x['sensor_qos_sha256'],prefix_pose_sha256=x['local_sha256'],prefix_imu_count=11989,prefix_lidar_count=589,prefix_lio_count=581,short_transport_pass=True,map_restored=False,reference_trajectory_restored=False,prefix_preflight_pass=True,promotion=False)
    write(out/'direct-prefix-receipt.json',receipt);print(json.dumps(receipt,indent=2),flush=True)
    return receipt

def prepare_data(p,r):
    s=case('rtk-slam',r['sequence']);require(s['contract_key']==p['contract_key']==os.environ.get('CASE_KEY',p['contract_key']),'current case mismatch')
    d=pathlib.Path('dataset-work/data-evidence');b=pathlib.Path('dataset-work/bundle')
    m=verify(s,b);snap=read(d/'current-logical.json')
    audit=semantic_verify(p,snap,m['files'])
    require(m['files']['calibration.json']==r['calibration_sha256'] and read(b/'source-receipt.json')==read(PRIVATE/'raw-source-receipt.json'),'current exact raw source/calibration identity')
    write(d/'bag_audit.json',audit)
    publish(s,b,pathlib.Path('runner-store'));public=restore(s,pathlib.Path('runner-store'),pathlib.Path('runner-input'))
    require(semantic_verify(p,snap,check_input(pathlib.Path('runner-input'))['files'])==audit,'sensor view changed')
    require(digest(OUT/'mapping.yaml')==r['prefix']['mapping_config_sha256'] and digest(OUT/'sensor_qos.yaml')==r['prefix']['sensor_qos_sha256'],'mapping configuration changed')
    shutil.copytree(d,OUT/'data-evidence');shutil.rmtree('dataset-work')
    write(OUT/'input-manifest.json',public)
    write(OUT/'source.json',dict(experiment_id=r['experiment_id'],semantic_equal=True,current_contract_key=s['contract_key'],historical_contract_key=r['prefix']['contract_key'],raw_source_equal=True,calibration_equal=True,mapping_config_sha256=digest(OUT/'mapping.yaml'),reference_excluded=True,map_restored=False,local_mapping_mode=True,promotion=False))

def check_build(r):
    prev=read(PRIVATE/'prior-build.json')
    current={l.split()[1]:l.split()[0] for l in (OUT/'diagnostic-binary-sha256.txt').read_text().splitlines()}
    require(len(current)==3 and all(prev[k]==v for k,v in current.items()),'diagnostic binary/source hashes differ from actual short prefix')
    write(OUT/'direct-build-receipt.json',dict(exact_binary_and_two_source_hashes=True,hashes=current,prior_artifact=r['prefix']['artifact_id']))

def main():
    a=argparse.ArgumentParser();a.add_argument('action',choices=('plan','recover','prepare','check-build'));a.add_argument('--zip',type=pathlib.Path);args=a.parse_args()
    r=read(REQ);p=plan(r)
    if args.action=='plan':
        write(OUT/'resolved-plan.json',p)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+p['contract_key']+'\nsnapshot='+p['decoder_snapshot']+'\n')
    elif args.action=='recover':
        if args.zip:prefix(args.zip,p,r)
        else:
            with tempfile.TemporaryDirectory() as td:
                z=pathlib.Path(td)/'prefix.zip';gh_download(os.environ['GITHUB_REPOSITORY'],r['prefix']['artifact_id'],z,'sha256:'+r['prefix']['sha256']);prefix(z,p,r)
    elif args.action=='prepare':prepare_data(p,r)
    else:check_build(r)
if __name__=='__main__':main()
