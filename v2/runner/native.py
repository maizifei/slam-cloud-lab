"""Native C00 consumer. The data layer knows nothing about this runner.
Local verified CAS is intentionally runner-ephemeral, not a public data cache."""
import argparse
import collections
import math
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'data'))
from common import *
from bundle import verify

FROZEN='042ed37914c387ba1b189786db3a2f1afbf44b94'
PROFILES={'native-10hz':(10,'native'),'native-1hz':(1,'run13')}
HISTORY={
    ('rtk-slam','construction_seq2'):{
        'metadata':'de1db9465a7e2658ed1e29e425a0a5d89b8306641ae54c31b012711b8fc45d89',
        'stamps':{'imu':'409399a235e56bc707b40baa0f40feb324bc27ff2616fa73eeb5a2d3de8206f8','lidar':'efe0639af8f71c1339325b30686d3098671384546a330920a0811b4223fd46b3','gnss':'d6192903e92a54bdcb179f93f5210efd66054facaf8ddd5e880772a51deca65e'}},
    ('msn-de','07_1128_outdoor_campus'):{
        'metadata':'f0252f15ba0c15f3bc759e19bb548ea89a2de8c81710ee658c32481a7a35ab40',
        'db':'4f6859f548f01f7d8abf9d63021308b615591293e28664c2075744d46bdabae9',
        'stamps':{'imu':'a5155504ab66d0b191c6496ce9ed562c6579d904b908375d0f8cc77708d9f943','lidar':'b229ea0ff9e049de7b5853a6108061d1dc60fad66bce1d79ed8c486d4eb12edf','gnss':'3c5c82fe92caf2f6b61bfb5038ddfdbc12b1b20a72d383110a844d0470d97b46'}}
}
def resolve(req):
    require(set(req)=={'experiment_id','fusion_profile','rate','cases'},'unexpected request keys')
    require(req['experiment_id']=='V2-P1-06-B1' and req['fusion_profile']=='lio-gnss-hf-legacy-c00' and req['rate']==1,'unsupported request/profile/rate')
    rows=[];seen=set()
    for c in req['cases']:
        require(set(c)=={'dataset','sequence','transport'},'unexpected case keys')
        k=(c['dataset'],c['sequence'])
        require(k in HISTORY and k not in seen,'B1 requires previously audited sequence; duplicate or missing lock')
        seen.add(k); s=case(*k)
        hz,kind=PROFILES[c['transport']]
        require((k[0]=='rtk-slam' and hz==10) or (k[0]=='msn-de' and hz==1),'wrong frozen transport')
        rows.append(dict(**c,id='--'.join(k),snapshot=s['snapshot'],key=s['contract_key'],kind=kind,hz=hz))
    require(rows,'empty plan')
    return dict(**{k:v for k,v in req.items() if k!='cases'},cases=rows,algorithm_revision=FROZEN,variant='e2c_default',gravity='baseline',promotion=False)

def publish(spec,bundle,store):
    store.mkdir(mode=0o700,parents=True,exist_ok=True)
    store.chmod(0o700)
    dest=store/spec['contract_key']
    require(not dest.exists(),'refuse overwrite of CAS key')
    m=verify(spec,bundle)
    # Atomic same-filesystem rename: do not duplicate large DB3 files.
    bundle.rename(dest)
    (dest/'bundle-manifest.json').chmod(0o400)
    return m

def restore(spec,store,view):
    dest=store/spec['contract_key']
    require(not view.exists(),'refuse overwrite of consumer view')
    m=verify(spec,dest)
    view.mkdir(); (view/'sensors').mkdir()
    files={k:v for k,v in m['files'].items() if k.startswith('sensors/') or k=='calibration.json'}
    for k in files:
        src=dest/k; target=view/k
        require(target.parent in (view,view/'sensors'),'unexpected sensor file nesting')
        os.link(src,target);target.chmod(0o444)
    public=dict(dataset=m['dataset'],sequence=m['sequence'],contract_key=m['contract_key'],roles=m['roles'],
                observation=m['observation'],topic_inventory=m['topic_inventory'],files=files)
    write(view/'input-manifest.json',public)
    (view/'input-manifest.json').chmod(0o444);(view/'sensors').chmod(0o555);view.chmod(0o555)
    return public

def check_input(view):
    m=read(view/'input-manifest.json')
    require(set(x.name for x in view.iterdir())=={'sensors','calibration.json','input-manifest.json'},'unexpected consumer paths')
    require(set(m['files'])=={str(p.relative_to(view)) for p in view.rglob('*') if p.is_file() and p.name!='input-manifest.json'},'consumer membership changed')
    verify_files(view,m['files'])
    return m

def configure(view,kind,root):
    import yaml
    m=check_input(view); c=read(view/'calibration.json'); o=m['observation']
    require(o['lidar']=='livox_ros_driver2/msg/CustomMsg','B1 native CustomMsg only')
    require(o['gnss_hz']==(10 if kind=='native' else 1),'transport and bundle mismatch')
    require(m['roles']=={'imu':'/livox/imu','lidar':'/rtk/livox_lidar','gnss':'/rtk/fixed'},'unsupported native topics')
    p=root/'config/rtk_slam/experiment.yaml'; cfg=yaml.safe_load(p.read_text())
    keys={'t_imu_lidar_m':3,'r_imu_lidar_row_major':9,'t_imu_antenna_m':3,'t_imu_base_m':3}
    require(set(c)==set(keys),'calibration contract differs')
    for k,n in keys.items():
        require(len(c[k])==n and all(math.isfinite(x) for x in c[k]),'invalid calibration '+k)
        cfg['frames'][k]=c[k]
    cfg['sequence']=m['sequence'] if kind=='native' else 'msn_campus_'+m['sequence']
    cfg['gnss']['rate_hz']=float(o['gnss_hz']);cfg['gnss']['accepted_quality_codes']=o['gnss_quality']
    require(cfg['initialize']['use_control_points'] is False,'reference must not initialize fusion')
    p.write_text(yaml.safe_dump(cfg))
    l=root/'config/rtk_slam/super_lio.yaml'; lio=yaml.safe_load(l.read_text())['/**']['ros__parameters']
    require(lio['lio.sensor.lidar_type']==1 and lio['lio.ros.lidar_topic']==m['roles']['lidar'] and lio['lio.ros.imu_topic']==m['roles']['imu'],'native LIO input mismatch')
    require(lio['lio.extrinsic.lidar_imu']==c['t_imu_lidar_m']+c['r_imu_lidar_row_major'],'LIO physical extrinsic mismatch')

def prepare_receipt(view,out,root):
    m=check_input(view);hist=HISTORY[m['dataset'],m['sequence']]
    require(m['files']['sensors/metadata.yaml']==hist['metadata'],'historical metadata mismatch')
    db=next(view.glob('sensors/*.db3'))
    if 'db' in hist:require(digest(db)==hist['db'],'historical MSN DB byte mismatch')
    sys.path.insert(0,str(root/'experiments/run13rp1'))
    import receipts
    counts={orig:m['topic_inventory'][name]['count'] for name,_,orig in receipts.TOPICS.values()}
    write(out/'receipt_conversion.json',{'written':counts})
    receipts.prepare(view/'sensors',out,out/'receipt_conversion.json')
    actual=read(out/'expected_receipt_manifest.json')
    require({k:v['sha256'] for k,v in actual.items()}==hist['stamps'],'historical header timestamps changed')
    write(out/'comparison.json',dict(dataset=m['dataset'],sequence=m['sequence'],contract_key=m['contract_key'],historical_header_stamps_pass=True,historical_metadata_pass=True,historical_db_bytes_pass=True if 'db' in hist else None,promotion=False))

def validate_replay(view,out,root):
    sys.path.insert(0,str(root/'experiments/run13rp1'));import receipts
    receipts.IDS=('C00',);receipts.verify(out)
    sys.path.insert(0,str(root/'experiments/run13e2c'));import audit
    a=audit.analyze(out/'C00');write(out/'association_audit.json',a)
    m=check_input(view);s=read(out/'C00/adapter_summary.json')
    n=m['topic_inventory'][m['roles']['lidar']]['count']
    require(s['lio_received']>=.98*n and s['lio_submitted']>=.97*n,'LIO coverage below threshold')
    require(s['heading_locked'] and s['gnss_submitted']>0,'no global fusion')
    require(a['counts']['GNSS_fixed']['buffered']>0 and a['counts']['LioAbsolute']['buffered']>0,'missing factors')
    require(a['state_every_n']==4 and a['delay_s']==.08 and not a['rejected'] and not a['buffered_outside_25ms'],'strict association failed')
    for name in ('lio_local.tum','hf_local.tum','traj_online.txt'):
        rows=[[float(x) for x in l.split()] for l in (out/'C00'/name).read_text().splitlines()]
        require(len(rows)>100 and all(len(r)==8 and all(map(math.isfinite,r)) for r in rows) and all(a[0]<b[0] for a,b in zip(rows,rows[1:])),'invalid trajectory '+name)
    write(out/'execution-receipt.json',dict(experiment_id='V2-P1-06-B1',dataset=m['dataset'],sequence=m['sequence'],contract_key=m['contract_key'],exact_callbacks=True,association_pass=True,lio_received=s['lio_received'],lio_submitted=s['lio_submitted'],heading_locked=True,replay_pass=True,promotion=False))

def main():
    p=argparse.ArgumentParser()
    p.add_argument('action',choices=['plan','publish','restore','configure','prepare','validate'])
    p.add_argument('--dataset');p.add_argument('--sequence');p.add_argument('--kind')
    p.add_argument('--bundle',type=P,default=P('dataset-work/bundle'))
    p.add_argument('--store',type=P,default=P('runner-store'));p.add_argument('--view',type=P,default=P('runner-input'))
    p.add_argument('--out',type=P,default=P('evidence/native'));p.add_argument('--root',type=P,default=P('.').resolve())
    p.add_argument('--request',type=P,default=Path(__file__).with_name('request.json'))
    a=p.parse_args()
    if a.action=='plan':
        r=resolve(read(a.request));write(a.out/'resolved-plan.json',r)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('matrix='+json.dumps({'include':r['cases']},separators=(',',':'))+'\n')
        return
    if a.action in ('publish','restore'):
        s=case(a.dataset,a.sequence)
        if a.action=='publish':
            require(s['contract_key']==os.environ.get('CASE_KEY',s['contract_key']),'plan key changed')
            publish(s,a.bundle,a.store)
            write(a.out/'cache-receipt.json',dict(contract_key=s['contract_key'],experiment_id='V2-P1-06-B1',cold_publish=True,warm_restore=False,scope='runner-local',manifest_sha256=digest(a.store/s['contract_key']/'bundle-manifest.json')))
        else:
            receipt=read(a.out/'cache-receipt.json')
            require(receipt['contract_key']==s['contract_key'] and receipt['cold_publish'] and receipt['manifest_sha256']==digest(a.store/s['contract_key']/'bundle-manifest.json'),'cache identity or manifest mismatch')
            m=restore(s,a.store,a.view);check_input(a.view)
            receipt.update(warm_restore=True,verified_payload=True,provider_called_on_restore=False,reference_excluded=True)
            write(a.out/'cache-receipt.json',receipt);write(a.out/'input-manifest.json',m)
    elif a.action=='configure':configure(a.view,a.kind,a.root)
    elif a.action=='prepare':prepare_receipt(a.view,a.out,a.root)
    else:validate_replay(a.view,a.out,a.root)
if __name__=='__main__':main()
