"""FPV2 C2-B: evidence-only ROS1 payload/clock/quality/calibration audit."""
import argparse,bisect,bz2,collections,hashlib,io,json,math,os,pathlib,re,shutil,struct,tempfile
from probe import ProbeFailure,need,write,digest,parse_config,run,safe_path
from inspect_source import members,fields,u32,time_ns,readn,reference
P=pathlib.Path
HERE=P(__file__).resolve().parent
MAX_CHUNK=128*1024**2
PRIM={'bool':'?','int8':'b','byte':'b','uint8':'B','char':'B','int16':'h','uint16':'H','int32':'i','uint32':'I','int64':'q','uint64':'Q','float32':'f','float64':'d'}
POINT_TYPES={1:'b',2:'B',3:'h',4:'H',5:'i',6:'I',7:'f',8:'d'}
def validate(r):
    a=json.loads((HERE/'c2a-request.json').read_text());need(r['experiment_id']=='V2-P1-06-C2-B' and r['c2a_run']==50712608416 and r['c2a_artifact']==17400094586,'C2-B provenance')
    need(r['source']==a['source'] and r['max_extract_bytes']==a['max_extract_bytes'] and r['bag']=={'path':'ugv_parking02.bag','bytes':7541787934,'sha256':'68d626e00824ddd7daa204c5ad64d159b37d39c743f97c996ae427d21518b424'},'C2-A source/bag lock changed')
    need(r['reference_kind']=='conditional_ins_6dof' and r['calibration_directory']=='20230426_calib' and r['map_status']=='candidate_only_not_registered','qualification boundary')
    need(len(r['files'])==9 and len(r['topics'])==13 and len({x['topic'] for x in r['topics']})==13,'locked inputs')
    for f,old in zip(r['files'][:4],a['files']):
        need(all(f[k]==v for k,v in old.items()) and re.fullmatch('[0-9a-f]{64}',f['sha256']),'C2-A input changed')
    for f in r['files'][4:]:
        need(f['path'].startswith('calibration_files/20230426_calib/calib/') and 0<f['bytes']<=1024**2 and re.fullmatch('[0-9a-f]{32}',f['md5']),'calibration lock')
    need([P(f['path']).name for f in r['files'][4:]]==['README.md','body_imu.yaml','ouster00.yaml','ouster00_imu.yaml','3dm_imu.yaml'],'calibration file set')
def schemas(root,definition):
    """Use the exact connection definition, never guess custom MD5/schema."""
    defs={};constants={};current=root
    for line in definition.splitlines():
        line=line.strip()
        if line.startswith('MSG: '):current=line[5:].strip();continue
        line=line.split('#',1)[0].strip()
        if not line or set(line)=={'='}:continue
        if '=' in line:
            k,v=line.split('=',1);constants.setdefault(current,{})[k.strip()]=v.strip();continue
        parts=line.split();need(len(parts)==2,'invalid embedded message definition')
        defs.setdefault(current,[]).append(tuple(parts))
    need(root in defs,'root schema missing')
    return defs,constants
class Wire:
    def __init__(self,b,defs):self.b=memoryview(b);self.i=0;self.defs=defs
    def read(self,n):
        need(0<=n<=len(self.b)-self.i,'truncated ROS1 payload');a=self.b[self.i:self.i+n];self.i+=n;return a
    def prim(self,t):
        fmt='<'+PRIM[t];return struct.unpack(fmt,self.read(struct.calcsize(fmt)))[0]
    def field(self,t,pkg,depth):
        need(depth<20,'message nesting')
        a=re.fullmatch(r'([^\[]+)\[(\d*)\]',t)
        if a:
            base,s=a.groups();n=int(s) if s else self.prim('uint32')
            if base in ('uint8','char','byte','int8'):return self.read(n)
            need(n<=10000,'nonbyte array budget');return [self.field(base,pkg,depth+1) for _ in range(n)]
        if t in PRIM:return self.prim(t)
        if t in ('time','duration'):
            s,n=struct.unpack('<II' if t=='time' else '<ii',self.read(8));need(0<=n<10**9,'invalid time');return s*10**9+n
        if t=='string':
            n=self.prim('uint32');need(n<=65536,'string budget');return bytes(self.read(n)).decode('utf-8')
        key='std_msgs/Header' if t=='Header' else t if '/' in t else pkg+'/'+t
        return self.message(key,depth+1)
    def message(self,key,depth=0):
        need(key in self.defs,'nested message schema missing: '+key)
        return {name:self.field(t,key.split('/')[0],depth) for t,name in self.defs[key]}
def decode(root,defs,data):
    w=Wire(data,defs);v=w.message(root);need(w.i==len(data),'wire schema did not consume exactly payload');return v
def record(f,end):
    if f.tell()==end:return None
    n=u32(readn(f,4));need(0<n<=2*1024**2,'record header limit')
    h=fields(readn(f,n));m=u32(readn(f,4));need(f.tell()+m<=end,'record bounds');return h,m
def bag_connections(p):
    out={}
    with p.open('rb') as f:
        need(readn(f,13)==b'#ROSBAG V2.0\n','unsupported bag');end=p.stat().st_size
        while (rec:=record(f,end)) is not None:
            h,n=rec
            if h[b'op']==b'\x07':
                need(n<=4*1024**2,'connection budget');d=fields(readn(f,n));cid=u32(h[b'conn'])
                topic=h[b'topic'].decode();typ=d[b'type'].decode();md5=d[b'md5sum'].decode();definition=d[b'message_definition'].decode()
                out[cid]=(topic,typ,md5,definition)
            else:f.seek(n,1)
    return out
def chunks(p):
    end=p.stat().st_size
    with p.open('rb') as f:
        readn(f,13)
        while (rec:=record(f,end)) is not None:
            h,n=rec
            if h[b'op']!=b'\x05':f.seek(n,1);continue
            size=u32(h[b'size']);need(0<size<=MAX_CHUNK and n<=MAX_CHUNK,'chunk budget')
            data=readn(f,n);mode=h[b'compression']
            if mode==b'none':raw=data
            elif mode==b'bz2':
                d=bz2.BZ2Decompressor();raw=d.decompress(data,max_length=size+1);need(d.eof,'incomplete bz2 chunk')
            elif mode==b'lz4':
                import lz4.frame
                d=lz4.frame.LZ4FrameDecompressor();raw=d.decompress(data,max_length=size+1);need(d.eof,'incomplete lz4 chunk')
            else:raise ProbeFailure('unknown chunk compression')
            need(len(raw)==size,'chunk length mismatch');yield io.BytesIO(raw),size,mode.decode()
def quant(x):
    if not x:return None
    a=sorted(x);return dict(min=a[0],p50=a[len(a)//2],p95=a[min(len(a)-1,int(.95*(len(a)-1)))],max=a[-1],mean=sum(a)/len(a))
class Aggregate:
    def __init__(self):
        self.count=0;self.stamps=[];self.offset=[];self.frames=collections.Counter();self.metrics={};self.categories={};self.nonfinite=collections.Counter();self.points={};self.point_layouts=collections.Counter();self.tf={};self.odom=[];self.fixes=[]
    def metric(self,k,v):
        if isinstance(v,bool) or isinstance(v,int) and abs(v)<100000:
            c=self.categories.setdefault(k,collections.Counter());s=str(v);c[s if s in c or len(c)<32 else 'other']+=1
        if isinstance(v,(int,float)):
            if math.isfinite(v):self.metrics.setdefault(k,[]).append(v)
            else:self.nonfinite[k]+=1
    def flatten(self,x,path=''):
        if isinstance(x,dict):
            for k,v in x.items():
                if k not in ('header','data','fields','transforms','child_frame_id'):self.flatten(v,path+'.'+k if path else k)
        elif isinstance(x,list):
            if len(x)<=36:
                for i,v in enumerate(x):self.flatten(v,path+'.'+str(i))
        elif isinstance(x,(int,float)):self.metric(path,x)
    def cloud(self,v):
        width,height,step,row=v['width'],v['height'],v['point_step'],v['row_step'];data=v['data'];fields=v['fields']
        need(width>0 and height>0 and step>0 and row>=width*step and len(data)==row*height,'bad PointCloud2 layout')
        layout=json.dumps(dict(fields=fields,width=width,height=height,point_step=step,row_step=row,bigendian=v['is_bigendian']),sort_keys=True);self.point_layouts[layout]+=1
        for f in fields:
            fmt=POINT_TYPES.get(f['datatype']);need(fmt is not None and f['count']>0 and f['offset']+struct.calcsize(fmt)*f['count']<=step,'bad cloud field')
            if f['name'].lower() not in ('t','time','timestamp','offset_time','time_offset','curvature'):continue
            code=('>' if v['is_bigendian'] else '<')+fmt;vals=[]
            for i in sorted({(width*height-1)*j//63 for j in range(64)}):
                y,x=divmod(i,width);a=struct.unpack_from(code,data,y*row+x*step+f['offset'])[0]
                if math.isfinite(a):vals.append(a)
            if vals:
                self.points.setdefault(f['name'],[]).append((min(vals),max(vals),vals[0],vals[-1]))
    def add(self,topic,record_ns,v):
        self.count+=1
        if 'header' in v:
            h=v['header'];stamp=h['stamp'];self.stamps.append(stamp);self.offset.append(record_ns-stamp);self.frames[h['frame_id']]+=1
        if topic=='/os_cloud_node/points':self.cloud(v);return
        if topic=='/tf_static':
            for t in v['transforms']:
                k=t['header']['frame_id']+' -> '+t['child_frame_id'];a=t['transform'];tr=[a['translation'][r] for r in ('x','y','z')];q=[a['rotation'][r] for r in ('x','y','z','w')];need(all(math.isfinite(v) for v in tr+q),'nonfinite static transform')
                x=self.tf.setdefault(k,dict(count=0,translation=tr,quaternion=q,max_translation_change=0.,max_quaternion_sign_invariant_change=0.));x['count']+=1
                x['max_translation_change']=max(x['max_translation_change'],math.dist(tr,x['translation']))
                x['max_quaternion_sign_invariant_change']=max(x['max_quaternion_sign_invariant_change'],min(math.dist(q,x['quaternion']),math.dist(q,[-a for a in x['quaternion']])))
            return
        if topic.endswith('/fix'):
            v=dict(v);valid=all(math.isfinite(v[k]) for k in ('latitude','longitude','altitude')) and abs(v['latitude'])<=90 and abs(v['longitude'])<=180
            self.metric('geodetic_finite_range',int(valid))
            if valid:self.fixes.append((v['header']['stamp'],v['latitude'],v['longitude'],v['altitude'],v['status']['status']))
            for k in ('latitude','longitude','altitude'):v.pop(k,None)
        if topic.endswith('/imu/data_raw'):
            for k in ('linear_acceleration','angular_velocity'):
                self.metric(k+'_norm',math.sqrt(sum(n*n for n in v[k].values())))
        if topic=='/3dm_ins/nav/odom':
            a=v['pose']['pose'];self.odom.append((v['header']['stamp'],[a['position'][k] for k in ('x','y','z')],[a['orientation'][k] for k in ('x','y','z','w')]))
            # Avoid publishing absolute positions, preserve only timing/variance.
            v=dict(v);pose=v.pop('pose');self.flatten(dict(pose_covariance=pose['covariance']))
        self.flatten(v)
    def result(self):
        s=self.stamps;g=[b-a for a,b in zip(s,s[1:])]
        r=dict(count=self.count,header_samples=len(s),frames=dict(self.frames),header_first_ns=min(s) if s else None,header_last_ns=max(s) if s else None,zero_header_count=sum(x==0 for x in s),header_backwards=sum(x<0 for x in g),header_duplicate_adjacent=sum(x==0 for x in g),header_gap_ns=quant(g),record_minus_header_ns=quant(self.offset),scalar_stats={k:quant(v) for k,v in self.metrics.items()},integer_histograms={k:dict(v) for k,v in self.categories.items()},nonfinite=dict(self.nonfinite))
        if self.point_layouts:r['point_layouts']=[dict(layout=json.loads(k),frames=n) for k,n in self.point_layouts.items()]
        if self.points:r['sampled_point_time_fields']={k:dict(unit='unverified',samples_per_frame_max=64,frames=len(v),min_value=min(x[0] for x in v),max_value=max(x[1] for x in v),sampled_span=quant([x[1]-x[0] for x in v]),last_minus_first=quant([x[3]-x[2] for x in v])) for k,v in self.points.items()}
        if self.tf:r['static_tf_edges']=self.tf
        return r
def nearest_deltas(a,b):
    b=sorted(b);need(bool(b),'missing paired timestamps');out=[]
    for t in a:
        i=bisect.bisect_left(b,t);j=min(range(max(0,i-1),min(len(b),i+1)),key=lambda j:abs(b[j]-t));out.append(abs(b[j]-t))
    return quant(out)
def ecef(f):
    _,la,lo,h,_=f;la=math.radians(la);lo=math.radians(lo);s=math.sin(la);c=math.cos(la);n=6378137./math.sqrt(1-.00669437999014*s*s)
    return ((n+h)*c*math.cos(lo),(n+h)*c*math.sin(lo),(n*(1-.00669437999014)+h)*s)
def pair_fixes(left,right):
    right=sorted(right);ts=[x[0] for x in right];d=[];sep=[];pairs=collections.Counter();used=set()
    for l in sorted(left):
        if not ts:break
        i=bisect.bisect_left(ts,l[0]);j=min(range(max(0,i-1),min(len(ts),i+1)),key=lambda j:abs(ts[j]-l[0]))
        if j in used or abs(ts[j]-l[0])>100000000:continue
        used.add(j);q=right[j];d.append(abs(q[0]-l[0]));sep.append(math.dist(ecef(l),ecef(q)));pairs[str(l[4])+','+str(q[4])]+=1
    return dict(pairs=len(d),header_abs_difference_ns=quant(d),status_pairs=dict(pairs),ecef_position_separation_m=quant(sep),scope='nearest header <=100 ms, finite fixes only; separation includes noise/latency, not a calibrated lever arm or heading measurement')
def scan(p,r,capture=None):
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
def ref_audit(p,odom):
    r=reference(p);a=[list(map(float,l.split())) for l in p.read_text().splitlines() if l.strip() and not l.startswith('#')]
    need(all(len(x)==8 and all(math.isfinite(v) for v in x) for x in a),'unexpected reference row')
    r.update(candidate_format='time x y z qx qy qz qw (verify frame)',quaternion_norm=quant([math.sqrt(sum(t*t for t in x[4:])) for x in a]),reference_independence='conditional_INS_not_independent_GNSS_truth')
    odom=sorted(odom);ts=[x[0] for x in odom];offset=[];errors=[]
    for x in a:
        t=round(x[0]*1e9);i=bisect.bisect_left(ts,t)
        if not ts:break
        j=min(range(max(0,i-1),min(len(ts),i+1)),key=lambda j:abs(ts[j]-t))
        if abs(ts[j]-t)<=50000000:
            offset.append(abs(ts[j]-t));errors.append(math.dist(x[1:4],odom[j][1]))
    r.update(raw_ins_timestamp_matches=len(offset),raw_ins_timestamp_delta_ns=quant(offset),unregistered_raw_coordinate_difference_m=quant([e for e in errors if math.isfinite(e)]),comparison_scope='diagnostic only; origin/pose frame unregistered; not a precision score')
    return r
def calib_summary(path):
    import yaml
    try:obj=yaml.safe_load(path.read_text())
    except yaml.YAMLError:return dict(parse_status='unsupported YAML syntax; review locked original')
    if not isinstance(obj,dict):return dict(parse_status='unsupported YAML structure; review locked original')
    # Preserve structural/physical numeric fields, not absolute paths or unrelated text.
    def clean(v):
        if isinstance(v,dict):return {str(k):clean(x) for k,x in v.items()}
        if isinstance(v,list):return [clean(x) for x in v]
        if isinstance(v,float) and not math.isfinite(v):return '<nonfinite>'
        if isinstance(v,(int,float,bool)) or v is None:return v
        if isinstance(v,str) and re.fullmatch(r'[A-Za-z0-9_./-]{1,80}',v) and not v.startswith('/home/'):return v
        return '<text omitted>'
    return clean(obj)
def work(r,out):
    result=dict(experiment_id=r['experiment_id'],source_run=r['c2a_run'],semantic_audit_pass=False,acquisitions=[],capabilities={'lio':'candidate_requires_review','gnss':'candidate_requires_quality_and_lever_arm','map':'not_registered','reference':'conditional_ins_not_independent_for_gnss'},promotion=False,executable_catalog=False)
    try:
        src=r['source'];cfg,_=parse_config(os.environ.pop('FPV2_RCLONE_CONFIG',''),src['remote'])
        with tempfile.TemporaryDirectory(prefix='fpv2-semantic-private-') as d:
            tmp=P(d);conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(cfg);del cfg
            paths=[]
            for i,lock in enumerate(r['files']):
                safe_path(lock['path']);p=tmp/f'input-{i}{P(lock["path"]).suffix}'
                need(shutil.disk_usage(tmp).free>lock['bytes']+1024**3,'disk budget')
                run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','3','--contimeout','15s','--timeout','90s','copyto',src['remote']+':'+src['dataset_directory']+'/'+lock['path'],str(p)],3000)
                need(p.stat().st_size==lock['bytes'] and digest(p,'md5')==lock['md5'],'source lock mismatch')
                sha=digest(p,'sha256');need('sha256' not in lock or lock['sha256']==sha,'C2-A SHA mismatch')
                paths.append(p);result['acquisitions'].append(dict(lock,sha256=sha));write(out/'qualification.json',result)
            conf.unlink();lock=r['bag'];entries=members(run(['7z','l','-slt','-ba',str(paths[1])],300).decode());need(entries==[dict(path=lock['path'],bytes=lock['bytes'],directory=False)],'archive member lock')
            need(lock['bytes']<=r['max_extract_bytes'] and shutil.disk_usage(tmp).free>lock['bytes']+1024**3,'unpack budget')
            dst=tmp/'extracted';dst.mkdir();run(['7z','x','-y','-spd','-o'+str(dst),str(paths[1]),lock['path']],1200)
            bag=dst/lock['path'];need(bag.is_file() and not bag.is_symlink() and bag.resolve().is_relative_to(dst.resolve()) and bag.stat().st_size==lock['bytes'] and digest(bag,'sha256')==lock['sha256'],'bag lock mismatch')
            result['calibration_files']={r['files'][i]['path']:calib_summary(paths[i]) for i in range(5,9)}
            write(out/'qualification.json',result)
            topics,modes,odom,cross=scan(bag,r)
            write(out/'bag_audit.json',dict(experiment_id=r['experiment_id'],topics=topics,chunk_compressions=modes,cross_sensor=cross,selected_topic_count=len(topics)))
            result.update(reference=ref_audit(paths[0],odom),actual_topics={k:v['count'] for k,v in topics.items()},semantic_audit_pass=True)
    except (ProbeFailure,OSError,ValueError,KeyError,TypeError,struct.error,ImportError) as e:
        result['failure']=str(e) if isinstance(e,ProbeFailure) else type(e).__name__
    finally:write(out/'qualification.json',result)
    need(result['semantic_audit_pass'],'semantic audit incomplete; see qualification')
def main():
    p=argparse.ArgumentParser();p.add_argument('--request',required=True,type=P);p.add_argument('--out',required=True,type=P);a=p.parse_args();r=json.loads(a.request.read_text());validate(r);write(a.out/'resolved-plan.json',dict(r,promotion=False,executable_catalog=False));work(r,a.out)
if __name__=='__main__':
    try:main()
    except ProbeFailure as e:raise SystemExit(str(e)) from None
