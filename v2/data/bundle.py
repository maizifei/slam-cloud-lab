"""Dataset bundle contract; consumer may access sensors/calibration, evaluator only reference."""
import sqlite3
from common import *
from normalizers import NORMALIZERS

MANIFEST='bundle-manifest.json'

def inventory_bag(root):
    dbs=list((root/'sensors').glob('*.db3'))
    require(bool(dbs) and (root/'sensors/metadata.yaml').is_file(),'ROS2 sqlite bag missing')
    topics={}
    for p in dbs:
        with sqlite3.connect('file:'+str(p.resolve())+'?mode=ro',uri=True) as c:
            for n,t,count,first,last in c.execute('select t.name,t.type,count(m.id),min(m.timestamp),max(m.timestamp) from topics t left join messages m on m.topic_id=t.id group by t.id'):
                require(count>0,'empty topic: '+n)
                if n in topics:
                    a=topics[n];require(a['type']==t,'topic type changed across parts')
                    a['count']+=count;a['first_record_ns']=min(a['first_record_ns'],first);a['last_record_ns']=max(a['last_record_ns'],last)
                else:topics[n]={'type':t,'count':count,'first_record_ns':first,'last_record_ns':last}
    return topics

def expected_counts(spec):
    s=spec['sequence_lock'];types=spec['topics']
    if spec['normalizer']=='rtk-slam':return {types[k]:v for k,v in zip(('lidar','imu','gnss'),s['counts'])}
    if spec['normalizer']=='msn-de':return {types[k]:v for k,v in zip(('imu','lidar','gnss'),s['counts'])}
    return s['counts']

def verify_topics(spec,topic_info,semantics):
    actual={t:d['count'] for t,d in topic_info.items()}
    require(actual==expected_counts(spec),'normalized topics/count mismatch (unexpected or missing streams)')
    roles=spec['topics']
    require(topic_info[roles['lidar']]['type']==semantics['lidar'],'lidar message type mismatch')
    require(topic_info[roles['imu']]['type']=='sensor_msgs/msg/Imu','IMU type mismatch')
    for k in roles:
        if k.startswith('gnss'):require(topic_info[roles[k]]['type']=='sensor_msgs/msg/NavSatFix','GNSS type mismatch')

def verify(spec, root):
    root=P(root);m=read(root/MANIFEST)
    require(m['schema_version']==1 and m['dataset']==spec['dataset'] and m['sequence']==spec['sequence'] and m['contract_key']==spec['contract_key'],'bundle identity mismatch')
    verify_files(root,m['files'],exact=True)
    require(set(x.name for x in root.iterdir())=={'reference','sensors','calibration.json','conversion.json','source-receipt.json',MANIFEST},'unexpected bundle layout')
    require(all(n.startswith(('sensors/','reference/')) or n in ('calibration.json','conversion.json','source-receipt.json') for n in m['files']),'unexpected bundle member')
    require(m['reference_evaluation_only'] is True and m['reference_scope']==spec['reference_scope'] and any(n.startswith('reference/') for n in m['files']),'missing reference or isolation')
    verify_topics(spec,inventory_bag(root),m['observation'])
    require(m['roles']==spec['topics'],'role mapping differs')
    require(m['topic_inventory']==inventory_bag(root),'topic inventory changed')
    return m

def normalize(spec,root):
    root=P(root);require(not root.exists(),'refuse overwrite of existing bundle')
    root.mkdir(parents=True)
    a,cal,observation,counts=NORMALIZERS[spec['normalizer']](spec,root)
    require(counts==expected_counts(spec),'normalizer returned wrong counts')
    write(root/'calibration.json',cal);write(root/'conversion.json',a)
    shutil.copyfile('source-receipt.json',root/'source-receipt.json')
    info=inventory_bag(root);verify_topics(spec,info,observation)
    m=dict(schema_version=1,dataset=spec['dataset'],sequence=spec['sequence'],contract_key=spec['contract_key'],provider=spec['provider'],normalizer=spec['normalizer'],conversion_snapshot=spec['snapshot'],roles=spec['topics'],observation=observation,topic_inventory=info,reference_evaluation_only=True,reference_scope=spec['reference_scope'],sensor_path='sensors',calibration_path='calibration.json',reference_path='reference',files={str(p.relative_to(root)):digest(p) for p in sorted(root.rglob('*')) if p.is_file()})
    write(root/MANIFEST,m)
    return verify(spec,root)
