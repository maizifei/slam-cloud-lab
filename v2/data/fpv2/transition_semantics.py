"""Audit an immutable transition candidate using existing provider/wire decoder.
A passing audit is not a sensor-time, calibration, GNSS or reference qualification.
"""
import argparse, hashlib, json, math, os, shutil, sys, tempfile, zipfile
from pathlib import Path
import numpy as np
import reference_audit as a
import coordinate_discovery as c
import inspect_semantics as sem
from inspect_source import members, reference
from inspect_semantics import bag_connections,schemas,Aggregate,need,chunks,record,u32,decode,readn,time_ns,nearest_deltas,pair_fixes
import collections
from probe import run
HERE=Path(__file__).resolve().parent
REQ=HERE/'c4a-request.json'
SENSORS={'imu':'/os_cloud_node/imu/data_raw','lidar':'/os_cloud_node/points'}
RAW={a.BASE+'gnss_'+k+'/'+t for k in a.ANT for t in ('fix','fix_info')}|{a.NAV}
def validate(r):
    a.require(r==dict(experiment_id='V2-P1-06-C4-A',sequence='ugv_transition01',prior_run=50751505896,prior_artifact=dict(id=17416832297,digest='sha256:d5e8190af754876b38eeae8a91d1e5dfc4f47e8274192c6838e66fa186b16d13'),max_extract_bytes=59055800320,min_reserve_bytes=8589934592,quality_association_max_ns=10000000,promotion=False,executable_catalog=False),'C4-A request lock')
def previous(z,r):
    q=json.loads(a.member(z,'qualification.json'));p=json.loads(a.member(z,'resolved-plan.json'));s=json.loads(a.member(z,'source-receipt.json'));b=json.loads(a.member(z,'bag_audit.json'))
    a.require(q['experiment_id']=='V2-P1-06-C3-D2' and q['audit_complete'] and q['discovery_pass'] and q['raw_archive_complete'] and q['sequence']==r['sequence'] and not q['promotion'],'D2 discovery not qualified')
    a.require(p['experiment_id']==q['experiment_id'] and p['source']['remote']=='gdrive' and p['source']['dataset_directory']=='FusionPortableV2_dataset_release','source discrepancy')
    a.require(len(b['bag_reports'])==1 and len(s['files'])==2,'D2 unexpected members')
    lock=b['bag_reports'][0];a.require(lock['path']==r['sequence']+'.bag' and lock['bytes']==32645006567 and lock['sha256']=='3d3dcb6cbffdd2266cd03e99026209eb3334fa052a36969b79c113a71639de28','D2 bag lock')
    return p,s,lock
def selected_locks(b,old):
    by={x['topic']:x for x in b['topics']}
    locks=[]
    for x in old['topics']:
        v=by[x['topic']];a.require((v['type'],v['message_md5'])==(x['type'],x['md5']),'transition schema identity differs')
        locks.append(dict(topic=x['topic'],type=v['type'],md5=v['message_md5'],count=v['count']))
    return locks
def ref_report(path,nav,stamps):
    rows=[]
    for line in path.read_text(encoding='utf-8-sig').splitlines():
        if not line.strip() or line.lstrip().startswith('#'):continue
        s=line.split();a.require(len(s)==8,'reference row width');v=[float(x) for x in s[1:]]
        a.require(all(math.isfinite(x) for x in v),'reference nonfinite')
        rows.append((a.exact_ns(s[0]),v[3:]))
    ts=[t for t,_ in rows];q=np.asarray([v for _,v in rows]);a.require(bool(rows),'empty reference')
    nt=sorted(int(x[0]) for x in nav)
    return dict(format_candidate='timestamp xyz quaternion fields, orientation unqualified',rows=len(rows),monotonic=a.mono(ts),quaternion_norm=a.stats(np.linalg.norm(q,axis=1)),distinct_quaternion_rows=int(len(np.unique(q,axis=0))),nearest_raw_ins_header_ns=a.stats([abs(nt[a.nearest(nt,t)]-t) for t in ts]) if nt else None,reference_inside_sensor_header_range={k:sum(min(v)<=t<=max(v) for t in ts) for k,v in stamps.items()},reference_independence='unverified; laser tracker candidate only',scope='numeric timestamps only; no frame/clock registration, no precision score')
def scan_capture(p,r,capture):
    cons=bag_connections(p);locks={x['topic']:x for x in r['topics']};selected={};agg={k:Aggregate() for k in locks};schema_report={}
    for cid,(topic,typ,md5,definition) in cons.items():
        if topic not in locks:continue
        lock=locks[topic];need((typ,md5)==(lock['type'],lock['md5']),'C2-A topic schema mismatch')
        defs,const=schemas(typ,definition);selected[cid]=(topic,typ,defs)
        schema_report[topic]=dict(type=typ,md5=md5,definition_sha256=hashlib.sha256(definition.encode()).hexdigest(),fields=[list(x) for x in defs[typ]],constants=const.get(typ,{}))
    need(set(schema_report)==set(locks),'selected topic missing')
    modes=collections.Counter()
    for f,end,mode in chunks(p):
        modes[mode]+=1
        while (rec:=record(f,end)) is not None:
            h,n=rec
            if h[b'op']!=b'\x02':f.seek(n,1);continue
            cid=u32(h[b'conn'])
            if cid not in selected:f.seek(n,1);continue
            topic,typ,defs=selected[cid];v=decode(typ,defs,readn(f,n));stamp=time_ns(h[b'time']);agg[topic].add(topic,stamp,v)
            if capture is not None:capture(topic,stamp,v)
    reports={k:dict(schema_report[k],**a.result()) for k,a in agg.items()}
    need(all(reports[k]['count']==v['count'] for k,v in locks.items()),'decoded counts differ from C2-A index')
    lidar=agg['/os_cloud_node/points'].stamps
    cross=dict(lidar_nearest_imu_header_abs_ns={k:nearest_deltas(lidar,agg[k].stamps) for k in ('/os_cloud_node/imu/data_raw','/stim300/imu/data_raw','/3dm_ins/imu/data_raw')},left_right_fix_diagnostic=pair_fixes(agg['/3dm_ins/gnss_left/fix'].fixes,agg['/3dm_ins/gnss_right/fix'].fixes),scope='header nearest-neighbor statistics, not synchronization or independent heading proof')
    return reports,dict(modes),agg['/3dm_ins/nav/odom'].odom,cross

def work(r,out,tmp,secret):
    import gdrive
    prior=c.fetch_zip(r['prior_artifact'],tmp)
    with zipfile.ZipFile(prior) as z:p,s,baglock=previous(z,r)
    old=a.read(HERE/'c2b-request.json');metadata=a.read(HERE/'c3a-request.json')['files'][2:]
    with zipfile.ZipFile(c.fetch_zip(s['source_inventory'],tmp)) as z:inv=json.loads(a.member(z,'inventory.json'))
    files=s['files']+metadata
    for v in files:c.known_lock(inv,v)
    conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(gdrive.config(secret,p['source']['remote']));del secret
    paths={};verified=[]
    try:
        for i,lock in enumerate(sorted(files,key=lambda v:v['bytes'])):
            dst=tmp/('source-'+str(i)+Path(lock['path']).suffix)
            receipt=c.discover_copy(conf,p['source'],lock,dst,r['min_reserve_bytes'])
            a.require(receipt['sha256']==lock['sha256'],'source SHA changed')
            paths[lock['path']]=dst;verified.append(receipt)
            a.write(out/'source-receipt.json',dict(provider=p['source']['provider'],files=verified,prior_artifact=r['prior_artifact'],source_inventory=s['source_inventory']))
    finally:conf.unlink(missing_ok=True)
    arc=paths['sensor_data/'+r['sequence']+'.7z'];ref=paths['groundtruth/traj/'+r['sequence']+'.txt']
    entries=members(run(['7z','l','-slt','-ba',str(arc)],300).decode())
    a.require(entries==[dict(path=baglock['path'],bytes=baglock['bytes'],directory=False)],'archive member lock')
    free=shutil.disk_usage(tmp).free;a.write(out/'disk-budget.json',dict(free_bytes=free,extract_bytes=baglock['bytes'],reserve=r['min_reserve_bytes']))
    a.require(baglock['bytes']<=r['max_extract_bytes'] and free>baglock['bytes']+r['min_reserve_bytes'],'extraction budget')
    dst=tmp/'extracted';dst.mkdir();run(['7z','x','-y','-spd','-o'+str(dst),str(arc),baglock['path']],3600)
    bag=dst/baglock['path'];a.require(bag.is_file() and not bag.is_symlink() and bag.resolve().is_relative_to(dst.resolve()) and bag.stat().st_size==baglock['bytes'] and a.sha(bag)==baglock['sha256'],'bag digest')
    arc.unlink()
    locks=selected_locks(baglock,old);rows={k:[] for k in RAW};stamps={k:[] for k in SENSORS}
    def capture(topic,t,v):
        if topic in rows:rows[topic].append((t,v))
        for k,n in SENSORS.items():
            if topic==n:stamps[k].append(v['header']['stamp'])
    topics,modes,nav,cross=scan_capture(bag,dict(topics=locks),capture)
    with zipfile.ZipFile(c.fetch_zip(a.read(HERE/'c3d-request.json')['semantic_artifact'],tmp)) as z:
        prev=json.loads(a.member(z,'bag_audit.json'))['topics']
    schema={k:topics[k]['definition_sha256']==prev[k]['definition_sha256'] for k in topics}
    a.write(out/'bag_audit.json',dict(experiment_id=r['experiment_id'],topics=topics,chunk_compressions=modes,cross_sensor=cross,prior_parking_wire_definition_equal=schema))
    quality={}
    for k in a.ANT:
        prefix=a.BASE+'gnss_'+k
        quality[k]=a.quality(rows[prefix+'/fix'],rows[prefix+'/fix_info'],{k:sorted(v) for k,v in stamps.items()},r['quality_association_max_ns'])
    a.write(out/'gnss_audit.json',dict(antennas=quality,gnss_observation_qualified=False,heading_qualified=False))
    co={'available':False,'reason':'no qualified coordinate or insufficient finite inputs'}
    try:
        fixes={k:c.fix_track(rows[a.BASE+'gnss_'+k+'/fix']) for k in a.ANT};co,_=c.coordinate_audit(a.nav_track(rows[a.NAV]),fixes,a.read(HERE/'c3d-request.json'))
    except (ValueError,TypeError,IndexError):pass
    cal={v['path']:sem.calib_summary(paths[v['path']]) for v in metadata if v['path'].endswith('.yaml')}
    # Do not infer a sequence's calibration assignment from a previous sequence.
    a.write(out/'calibration.json',dict(release_metadata=cal,sequence=r['sequence'],candidate_set='20230426_calib',assignment_qualified=False,scope='locked configuration and candidate calibration evidence; review sequence assignment and static TF before conversion'))
    a.write(out/'evaluation.json',dict(reference=ref_report(ref,nav,stamps),ins_coordinate_diagnostic=co,independent_accuracy_evaluated=False))
    return dict(audit_complete=True,payload_decode_pass=True,wire_schema_matches_parking=all(schema.values()),sensor_counts={k:len(v) for k,v in stamps.items()},gnss_observation_qualified=False,reference_independent_qualified=False,calibration_assignment_qualified=False,normalization_qualified=False)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',required=True,type=Path);x=ap.parse_args();r=a.read(REQ);validate(r)
    out=x.out.resolve();out.mkdir(parents=True,exist_ok=True);a.write(out/'resolved-plan.json',r)
    result=dict(experiment_id=r['experiment_id'],audit_complete=False,promotion=False,executable_catalog=False,algorithm_run=False)
    sys.path[:0]=[str(HERE.parent),str(HERE.parent/'plugins'),str(HERE.parent.parent)]
    secret=os.environ.pop('GDRIVE_RCLONE_CONFIG','')
    try:
        with tempfile.TemporaryDirectory(prefix='fpv2-c4a-private-') as td:result.update(work(r,out,Path(td),secret))
    except Exception as e:
        result['failure_type']=type(e).__name__
        raise RuntimeError('C4-A audit failed: '+type(e).__name__) from None
    finally:a.write(out/'qualification.json',result)
if __name__=='__main__':main()
