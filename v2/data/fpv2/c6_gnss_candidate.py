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
    names={k for k in indexed if '/gnss_' in k and k.endswith(('/fix','/fix_info')) or '/3dm_ins/nav/' in k and k.endswith(('/odom','/heading','/dual_antenna_status','/aiding_summary','/status'))}
    rows={k:[] for k in names}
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
            v=decode(typ,defs,readn(chunk,n));agg[topic].add(topic,time_ns(h[b'time']),v)
            rows[topic].append({'record_ns':time_ns(h[b'time']),'message':v})
    r['decoded_counts']={k:{'actual':a.count,'expected':indexed[k]['count']} for k,a in agg.items()}
    need(all(a.count==indexed[k]['count'] for k,a in agg.items()),'decoded count mismatch')
    reports={k:dict(meta[k],**a.result()) for k,a in agg.items()}
    import bisect,math
    summary={}
    def stamp(row, clock):
        return row['message']['header']['stamp'] if clock=='header' else row['record_ns']
    for side in ('left','right'):
        prefix='/3dm_ins/gnss_'+side
        fixes=rows[prefix+'/fix'];infos=rows[prefix+'/fix_info']
        need(bool(fixes) and bool(infos),'missing fix or quality stream')
        clock='header' if all('header' in x['message'] and 'stamp' in x['message']['header'] for x in fixes+infos) else 'record'
        infos=sorted(infos,key=lambda x:stamp(x,clock))
        r.setdefault('association_clock',{})[side]=clock
        r.setdefault('message_fields',{})[side]={'fix':sorted(fixes[0]['message']),'fix_info':sorted(infos[0]['message'])}
        ts=[stamp(x,clock) for x in infos];used=set();accepted=[];hist=collections.Counter();deltas=[]
        for row in fixes:
            v=row['message'];t=stamp(row,clock);i=bisect.bisect_left(ts,t)
            j=min(range(max(0,i-1),min(len(ts),i+1)),key=lambda j:abs(ts[j]-t))
            if j in used or abs(ts[j]-t)>50000000:hist['unmatched']+=1;continue
            used.add(j);deltas.append(abs(ts[j]-t));info=infos[j]['message'];quality=info['fix_type'];hist[str(quality)]+=1
            cov=v['position_covariance']
            if quality==6 and info['num_sv']>=4 and all(math.isfinite(v[k]) for k in ('latitude','longitude','altitude')) and abs(v['latitude'])<=90 and abs(v['longitude'])<=180 and v['position_covariance_type'] in (2,3) and all(math.isfinite(cov[k]) and cov[k]>0 for k in (0,4,8)):
                accepted.append(dict(stamp_ns=v['header']['stamp'],association_clock=clock,quality_record_ns=infos[j]['record_ns'],latitude=v['latitude'],longitude=v['longitude'],altitude=v['altitude'],covariance=cov,quality=quality))
        times=sorted(x['stamp_ns'] for x in accepted)
        summary[side]=dict(association_clock=clock,quality_time_semantics_verified=False,total=len(fixes),matched_quality=dict(hist),fixed_candidate_count=len(accepted),max_fixed_gap_s=max((b-a for a,b in zip(times,times[1:])),default=0)/1e9,match_max_ns=max(deltas,default=None))
        (out/(side+'-fixed-candidate.json')).write_text(json.dumps(accepted))
    print(json.dumps({'sequence':seq,'gnss_candidate_summary':summary,'nav_schemas':{k:v for k,v in reports.items() if '/nav/' in k}}))
    return {'topics':reports,'candidate_summary':summary,'semantic_admission':False}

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
except Exception as e:r['error_type']=type(e).__name__;r['error']=str(e)[:200] if type(e).__name__=='ProbeFailure' else (str(e)[:120] if isinstance(e,KeyError) else 'see stage evidence');r['error_location']=__import__('traceback').extract_tb(e.__traceback__)[-1].lineno
(out/'qualification.json').write_text(json.dumps(r,indent=2))
print(json.dumps({k:v for k,v in r.items() if k!='bags'}|{'bag_count':len(r.get('bags',[]))}))
sys.exit(0 if r['discovery_pass'] else 1)
