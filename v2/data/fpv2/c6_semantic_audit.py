import sys,os,json,pathlib,tempfile,shutil
sys.path.insert(0,'v2/data/plugins')
from gdrive import config
from inspect_source import members,ros1,ros2
from probe import run,digest,need
from inspect_semantics import bag_connections,chunks,record,decode,schemas,Aggregate,nearest_deltas,pair_fixes
from inspect_source import u32,time_ns,readn
import hashlib,collections
P=pathlib.Path
seq=sys.argv[1]
j=json.loads(P('v2/data/fpv2/c6a-source-inventory.json').read_text())
a=next(x for x in j['archives'] if x['sequence']==seq)
lock=json.loads(P('v2/data/fpv2/c6-d1-locks.json').read_text())['bags'][seq]
def audit(p):
    indexed={t['topic']:t for t in lock['topics']}
    names={k for k in indexed if k=='/os_cloud_node/points' or k=='/tf_static' or k.endswith('/imu/data_raw') and '/stereo/' not in k or '/gnss_' in k and k.endswith(('/fix','/fix_info')) or k.endswith('/dual_antenna_status')}
    selected={};agg={k:Aggregate() for k in names};meta={}
    for cid,(topic,typ,md5,definition) in bag_connections(p).items():
        if topic not in names:continue
        need(typ==indexed[topic]['type'] and md5==indexed[topic]['message_md5'],'schema lock mismatch')
        defs,const=schemas(typ,definition);selected[cid]=(topic,typ,defs)
        meta[topic]={'type':typ,'md5':md5,'constants':const.get(typ,{}),'definition_sha256':hashlib.sha256(definition.encode()).hexdigest()}
    need(set(meta)==names,'missing schema')
    for chunk,end,mode in chunks(p):
        while (rec:=record(chunk,end)) is not None:
            h,n=rec
            if h[b'op']!=bytes([2]) or u32(h[b'conn']) not in selected:chunk.seek(n,1);continue
            topic,typ,defs=selected[u32(h[b'conn'])]
            agg[topic].add(topic,time_ns(h[b'time']),decode(typ,defs,readn(chunk,n)))
    r['decoded_counts']={k:{'actual':a.count,'expected':indexed[k]['count']} for k,a in agg.items()}
    need(all(a.count==indexed[k]['count'] for k,a in agg.items()),'decoded count mismatch')
    reports={k:dict(meta[k],**a.result()) for k,a in agg.items()}
    cross={k:nearest_deltas(agg['/os_cloud_node/points'].stamps,a.stamps) for k,a in agg.items() if k.endswith('/imu/data_raw')}
    left='/3dm_ins/gnss_left/fix';right='/3dm_ins/gnss_right/fix'
    print(json.dumps({'semantic_summary':seq,'cloud':reports['/os_cloud_node/points'].get('point_layouts'),'point_time':reports['/os_cloud_node/points'].get('sampled_point_time_fields'),'static_tf':reports['/tf_static'].get('static_tf_edges'),'imu_timing':cross,'gnss_quality':{k:v['integer_histograms'] for k,v in reports.items() if k.endswith(('/fix_info','/dual_antenna_status'))}}))
    return {'topics':reports,'lidar_nearest_imu_header_abs_ns':cross,'gnss_pair_diagnostic':pair_fixes(agg[left].fixes,agg[right].fixes) if left in agg and right in agg else None,'semantic_admission':False}
out=P('c6-evidence');out.mkdir(exist_ok=True)
r={'sequence':seq,'discovery_pass':False,'executable':False,'source_lock':a}
try:
    with tempfile.TemporaryDirectory(dir='.') as td:
        tmp=P(td).resolve();conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
        archive=tmp/'source.7z'
        need(shutil.disk_usage(tmp).free>a['bytes']+1024**3,'download disk budget')
        r['stage']='download'
        run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--timeout','90s','copyto','gdrive:FusionPortableV2_dataset_release/'+a['path'],str(archive)],3000)
        conf.unlink()
        r['stage']='source_hash_verification'
        need(archive.stat().st_size==a['bytes'] and digest(archive,'md5')==a['md5'] and digest(archive,'sha256')==a['sha256'],'source lock mismatch')
        r['payload_verified']=True
        r['stage']='archive_listing'
        entries=members(run(['7z','l','-slt','-ba',str(archive)],300).decode())
        r['members']=entries
        bags=[b for b in entries if not b['directory'] and P(b['path']).suffix.lower() in ('.bag','.db3')]
        need(0<len(bags)<=8,'unsupported archive')
        total=sum(b['bytes'] for b in bags)
        r['extract_bytes']=total;r['free_before_extract']=shutil.disk_usage(tmp).free
        need(r['free_before_extract']>total+2*1024**3,'extraction disk budget')
        dst=tmp/'extracted';dst.mkdir()
        r['bags']=[]
        for b in bags:
            r['stage']='extract'
            run(['7z','x','-y','-spd','-o'+str(dst),str(archive),b['path']],1800)
            p=dst/b['path']
            need(p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(dst) and p.stat().st_size==b['bytes'],'member mismatch')
            r['stage']='bag_hash_and_index'
            need(b['path']==lock['path'] and b['bytes']==lock['bytes'] and digest(p,'sha256')==lock['sha256'],'native bag lock mismatch')
            r['bags'].append(dict(b,sha256=lock['sha256'],audit=audit(p)))
            p.unlink()
        r['stage']='complete'
        r['discovery_pass']=True
except Exception as e:r['error_type']=type(e).__name__;r['error']=str(e)[:200] if type(e).__name__=='ProbeFailure' else 'see stage evidence';r['error_location']=__import__('traceback').extract_tb(e.__traceback__)[-1].lineno
(out/'qualification.json').write_text(json.dumps(r,indent=2))
print(json.dumps({k:v for k,v in r.items() if k!='bags'}|{'bag_count':len(r.get('bags',[]))}))
sys.exit(0 if r['discovery_pass'] else 1)
