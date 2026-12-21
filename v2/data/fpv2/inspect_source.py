"""C2-A: bounded, checksum-locked FPV2 format discovery. No normalization or replay."""
import argparse,collections,hashlib,json,math,os,pathlib,re,shutil,sqlite3,struct,tempfile
from probe import ProbeFailure,need,write,digest,parse_config,run,safe_path,validate_req
P=pathlib.Path
HERE=P(__file__).resolve().parent
def validate(r):
    need(set(r)=={'experiment_id','source_qualification_run','source_qualification_artifact','source','files','max_extract_bytes','max_bag_files'},'C2 request schema')
    need(r['experiment_id']=='V2-P1-06-C2-A' and r['source_qualification_run']==50710722847 and r['source_qualification_artifact']==17400386537,'wrong provenance')
    validate_req(r['source'])
    need(r['source']==json.loads((HERE/'c1-r3-retry.json').read_text()),'C1 source changed')
    need(0<r['max_extract_bytes']<=10*1024**3 and 0<r['max_bag_files']<=8,'extraction limit')
    expected=[r['source']['reference_lock']['path'],r['source']['sensor_lock']['path'],'calibration_files/dataset_cfg/dataset_info.yaml','calibration_files/dataset_cfg/dataset_sensor_calibration.yaml']
    need([f['path'] for f in r['files']]==expected,'C2 file set changed')
    for i,f in enumerate(r['files']):
        need(set(f)==({'path','bytes','md5','sha256'} if i<2 else {'path','bytes','md5'}),'file lock fields')
        safe_path(f['path']);need(0<f['bytes']<= (r['source']['max_sensor_bytes'] if i==1 else 64*1024**2) and re.fullmatch('[0-9a-f]{32}',f['md5']),'file size/hash lock')
        if i<2:
            lock=r['source'][('reference_lock','sensor_lock')[i]]
            need(all(f[k]==v for k,v in lock.items()) and re.fullmatch('[0-9a-f]{64}',f['sha256']),'C1 lock mismatch')
def members(text):
    out=[]
    for block in re.split(r'\n\s*\n',text.strip()):
        fields=dict(line.split(' = ',1) for line in block.splitlines() if ' = ' in line)
        if not fields:continue
        need('Path' in fields and 'Size' in fields,'unexpected archive listing record')
        p=safe_path(fields['Path'])
        need(not re.search(r'[:\x7f*?\[\]]',p),'nonportable member path')
        attrs=fields.get('Attributes','')
        need(not any(k in fields for k in ('Symbolic Link','Hard Link','Alternate Stream')) and not re.search(r'(?:^|\s)l[rwx-]{9}',attrs),'archive links prohibited')
        d=fields.get('Folder')=='+' or attrs.startswith('D')
        n=int(fields['Size']);need(n>=0,'invalid member size')
        out.append(dict(path=p,bytes=n,directory=d))
    need(bool(out) and len(out)<=20000 and len({x['path'].casefold() for x in out})==len(out),'invalid or duplicate archive members')
    files={x['path'] for x in out if not x['directory']}
    need(not any('/'.join(p.split('/')[:i]) in files for p in files for i in range(1,len(p.split('/')))),'file/dir collision')
    return out
def fields(b):
    d={};i=0
    while i<len(b):
        need(i+4<=len(b),'truncated bag header field');n=struct.unpack_from('<I',b,i)[0];i+=4
        need(0<n<=len(b)-i,'invalid bag header field')
        k,v=b[i:i+n].split(b'=',1);i+=n
        need(k not in d,'duplicate bag field');d[k]=v
    return d
def u32(b):return struct.unpack('<I',b)[0]
def time_ns(b):
    s,n=struct.unpack('<II',b);need(n<10**9,'invalid ros time');return s*10**9+n
def readn(f,n):
    a=f.read(n);need(len(a)==n,'truncated bag record');return a
def ros1(p):
    conns={};times=collections.defaultdict(list);record_count=0;end=p.stat().st_size
    with p.open('rb') as f:
        need(readn(f,13)==b'#ROSBAG V2.0\n','not ROS bag v2')
        while f.tell()<end:
            nh=u32(readn(f,4));need(0<nh<=2*1024**2,'bag header limit')
            h=fields(readn(f,nh));n=u32(readn(f,4));need(f.tell()+n<=end,'bag record exceeds file')
            op=h[b'op'];record_count+=1;need(record_count<=1000000,'too many bag records')
            if op==b'\x07':
                need(n<=4*1024**2,'connection metadata too large');d=fields(readn(f,n));cid=u32(h[b'conn'])
                x=(h[b'topic'].decode(),d[b'type'].decode(),d.get(b'md5sum',b'').decode())
                need(cid not in conns or conns[cid]==x,'connection changed');conns[cid]=x
            elif op==b'\x04':
                cid=u32(h[b'conn']);count=u32(h[b'count']);need(n==count*12 and count<=2000000,'invalid bag index')
                need(sum(map(len,times.values()))+count<=5000000,'bag index budget')
                for s,ns,_ in struct.iter_unpack('<III',readn(f,n)):
                    need(ns<10**9,'invalid index stamp');times[cid].append(s*10**9+ns)
            else:f.seek(n,1)
    need(bool(times) and all(cid in conns for cid in times),'bag unindexed or incomplete connections')
    combined=collections.defaultdict(list)
    for cid,ts in times.items():combined[conns[cid]].extend(ts)
    return [summary(topic,typ,ts,md5) for (topic,typ,md5),ts in sorted(combined.items())]
def summary(topic,typ,ts,md5=None):
    need(bool(ts),'no record timestamps');ts.sort();span=ts[-1]-ts[0]
    return dict(topic=topic,type=typ,message_md5=md5,count=len(ts),first_record_ns=ts[0],last_record_ns=ts[-1],mean_hz=(len(ts)-1)*1e9/span if span else None,max_record_gap_ns=max((b-a for a,b in zip(ts,ts[1:])),default=0),duplicate_record_stamps=sum(a==b for a,b in zip(ts,ts[1:])))
def ros2(p):
    with sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        need(db.execute("select count(*) from messages").fetchone()[0]<=5000000,'db message budget')
        out=[]
        for tid,name,typ in db.execute("select id,name,type from topics order by name"):
            ts=[row[0] for row in db.execute("select timestamp from messages where topic_id=? order by timestamp",(tid,))]
            if ts:out.append(summary(name,typ,ts))
        need(bool(out),'no db messages');return out
def reference(p):
    widths=collections.Counter();numeric=[];bad=0;comments=0
    for line in p.read_text(encoding='utf-8-sig').splitlines():
        if not line.strip() or line.lstrip().startswith('#'):comments+=1;continue
        parts=line.replace(',',' ').split();widths[len(parts)]+=1
        try:
            vals=[float(x) for x in parts]
            need(all(math.isfinite(x) for x in vals),'nonfinite reference')
            numeric.append(vals[0])
        except (ValueError,IndexError,ProbeFailure):bad+=1
    need(bool(numeric),'no numeric reference rows')
    return dict(numeric_rows=len(numeric),non_numeric_rows=bad,blank_comment_rows=comments,column_counts=dict(widths),first_column_min=min(numeric),first_column_max=max(numeric),first_column_nondecreasing=all(a<=b for a,b in zip(numeric,numeric[1:])),first_column_semantics='unknown',pose_frame='unknown',independence='unknown')
def config_summary(p):
    import yaml
    try:doc=yaml.safe_load(p.read_text())
    except yaml.YAMLError:raise ProbeFailure('invalid release configuration YAML') from None
    matches=[];calibration=set()
    def visit(x,path=()):
        if isinstance(x,dict):
            for k,v in x.items():
                key=str(k)
                if 'ugv_parking02' in key.lower() or isinstance(v,str) and 'ugv_parking02' in v.lower():
                    matches.append('/'.join(path+(key,)))
                    scan(v)
                    if isinstance(v,str):scan(x)
                visit(v,path+(key,))
        elif isinstance(x,list):
            for i,v in enumerate(x):visit(v,path+(str(i),))
    def scan(x):
        if isinstance(x,dict):
            for k,v in x.items():scan(k);scan(v)
        elif isinstance(x,list):
            for v in x:scan(v)
        elif isinstance(x,str):calibration.update(re.findall(r'\d{8}_calib',x))
    visit(doc)
    return dict(top_level_keys=[str(k) for k in doc] if isinstance(doc,dict) else [],sequence_matching_key_paths=matches[:50],sequence_calibration_name_hints=sorted(calibration),calibration_semantics='unverified')
def work(r,out):
    result=dict(experiment_id=r['experiment_id'],source_qualification_run=r['source_qualification_run'],acquisitions=[],discovery_pass=False,capabilities={'LIO':'unknown','GNSS':'unknown','map':'unknown','reference_independence':'unknown'},promotion=False,executable_catalog=False)
    try:
        src=r['source'];raw=os.environ.pop('FPV2_RCLONE_CONFIG','');cfg,root=parse_config(raw,src['remote']);del raw
        with tempfile.TemporaryDirectory(prefix='fpv2-c2-private-') as td:
            tmp=P(td);conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(cfg);del cfg
            prefix=src['remote']+':'+src['dataset_directory']+'/'
            def copy(remote,dst):
                run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','3','--contimeout','15s','--timeout','90s','copyto',remote,str(dst)],3000)
            paths=[]
            for i,lock in enumerate(r['files']):
                p=tmp/('source-'+str(i)+P(lock['path']).suffix);need(shutil.disk_usage(tmp).free>lock['bytes']+1024**3,'download disk budget')
                copy(prefix+lock['path'],p)
                need(p.stat().st_size==lock['bytes'] and digest(p,'md5')==lock['md5'],'locked source mismatch')
                sha=digest(p,'sha256');need('sha256' not in lock or sha==lock['sha256'],'C1 SHA256 mismatch')
                result['acquisitions'].append(dict(lock,sha256=sha));paths.append(p);write(out/'qualification.json',result)
            conf.unlink()
            result['reference']=reference(paths[0])
            result['release_configuration']={r['files'][i]['path']:config_summary(paths[i]) for i in (2,3)}
            entries=members(run(['7z','l','-slt','-ba',str(paths[1])],300).decode('utf-8'))
            write(out/'archive_members.json',dict(experiment_id=r['experiment_id'],entries=entries))
            bags=[x for x in entries if not x['directory'] and P(x['path']).suffix.lower() in ('.bag','.db3')]
            result['archive_member_count']=len(entries);result['bag_candidates']=bags
            need(0<len(bags)<=r['max_bag_files'],'no supported bag or bag count out of budget')
            total=sum(x['bytes'] for x in bags);need(total<=r['max_extract_bytes'] and shutil.disk_usage(tmp).free>total+1024**3,'extraction budget')
            dst=tmp/'extracted';dst.mkdir()
            for b in bags:
                run(['7z','x','-y','-spd','-o'+str(dst),str(paths[1]),b['path']],1200)
                p=dst/b['path'];need(p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(dst.resolve()) and p.stat().st_size==b['bytes'],'extracted member mismatch')
            result['bag_reports']=[]
            for b in bags:
                p=dst/b['path'];fmt='ros1_bag_v2' if p.suffix.lower()=='.bag' else 'ros2_sqlite3'
                topics=ros1(p) if fmt=='ros1_bag_v2' else ros2(p)
                result['bag_reports'].append(dict(path=b['path'],bytes=b['bytes'],sha256=digest(p,'sha256'),format=fmt,topics=topics,record_time_only=True,header_time_and_sensor_semantics='unverified'))
                write(out/'qualification.json',result)
            result['discovery_pass']=True
    except (ProbeFailure,OSError,ValueError,KeyError,TypeError,struct.error,sqlite3.Error) as e:
        result['failure']=str(e) if isinstance(e,ProbeFailure) else type(e).__name__
    finally:write(out/'qualification.json',result)
    need(result['discovery_pass'],'C2-A discovery incomplete; read compact evidence')
def main():
    a=argparse.ArgumentParser();a.add_argument('--request',type=P,required=True);a.add_argument('--out',type=P,required=True);a=a.parse_args()
    r=json.loads(a.request.read_text());validate(r);write(a.out/'resolved-plan.json',dict(r,promotion=False,executable_catalog=False));work(r,a.out)
if __name__=='__main__':
    try:main()
    except ProbeFailure as e:raise SystemExit(str(e)) from None
