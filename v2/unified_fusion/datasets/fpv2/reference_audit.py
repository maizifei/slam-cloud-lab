"""C3-C: offline conditional reference diagnostic and raw GNSS quality audit.
Never supply INS/reference/GNSS data to an estimator or authorize a benchmark.
"""
import argparse,bisect,collections,decimal,hashlib,json,math,os,pathlib,re,shutil,struct,sys,tempfile,zipfile
import numpy as np
P=pathlib.Path
HERE=P(__file__).resolve().parent
ARMS=('legacy_last_start','max_start','max_end')
ANT=('left','right')
BASE='/3dm_ins/'
NAV=BASE+'nav/odom'
DUAL=BASE+'nav/dual_antenna_status'
def require(ok,msg):
    if not ok: raise ValueError(msg)
def read(p):return json.loads(p.read_text())
def write(p,v):p.write_text(json.dumps(v,indent=2,sort_keys=True,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def stats(x):
    if not len(x):return None
    a=np.asarray(x,dtype=float);require(np.all(np.isfinite(a)),'nonfinite statistic')
    return dict(count=len(a),min=float(a.min()),p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),max=float(a.max()),mean=float(a.mean()),rmse=float(np.sqrt(np.mean(a*a))))
def mono(t):return len(t)>1 and all(a<b for a,b in zip(t,t[1:]))
def exact_ns(t):return int((decimal.Decimal(t)*10**9).to_integral_value(rounding=decimal.ROUND_HALF_EVEN))
def parse_tum(raw):
    rows=[]
    for line in raw.decode('utf-8-sig').splitlines():
        if not line.strip() or line.lstrip().startswith('#'):continue
        a=line.split();require(len(a)==8,'TUM row width')
        p=[float(x) for x in a[1:]];require(all(math.isfinite(x) for x in p) and abs(np.linalg.norm(p[3:])-1)<.01,'invalid TUM row')
        rows.append((exact_ns(a[0]),p[:3]))
    t=[x[0] for x in rows];require(mono(t),'nonmonotonic TUM stamps')
    return np.array(t,dtype=np.int64),np.array([x[1] for x in rows])
def stamps(raw):
    vals=[]
    for line in raw.decode().splitlines():
        a,b=map(int,line.split());require(0<=b<10**9,'invalid stamp');vals.append(a*10**9+b)
    require(len(set(vals))==len(vals),'duplicate timestamp')
    return vals
def seq_digest(a):return hashlib.sha256(b''.join(struct.pack('<q',v) for v in a)).hexdigest()
def member(z,name,cap=8*1024**2):
    require(z.namelist().count(name)==1 and z.getinfo(name).file_size<=cap,'artifact member lock')
    return z.read(name)
def check_replay(raw,compact,r):
    q=json.loads(member(compact,'replay/qualification.json'));plan=json.loads(member(compact,'replay/resolved-plan.json'))
    require(q['experiment_id']=='V2-P1-06-C3-B-B-R' and q['qualification_pass'] and q['transport_exact_pass'] and not q['promotion'],'replay qualification lock')
    require(plan['input_manifest']['contract_key']==r['contract_key'],'candidate contract mismatch')
    t={}
    for k,n in [('imu',7999),('lidar',800)]:
        a=stamps(member(raw,'replay/expected_'+k+'.stamps'))
        require(len(a)==n and seq_digest(a)==plan['expected_delivery'][k]['ordered_ns_sha256'],'expected receipt hash')
        for arm in ARMS:
            require(q['arms'][arm]['runtime_pass'] and q['arms'][arm]['delivery'][k]['exact_ordered_match'],'qualified replay arm')
            require(stamps(member(raw,f'replay/{arm}/{k}.stamps'))==a,'raw receipt mismatch')
        t[k]=sorted(a)
    poses={a:parse_tum(member(raw,f'replay/{a}/trajectory.tum')) for a in ARMS}
    require(all(len(poses[a][0])==q['arms'][a]['poses'] for a in ARMS),'trajectory row count mismatch')
    return t,poses
def nearest(a,t):
    i=bisect.bisect_left(a,t);c=range(max(0,i-1),min(len(a),i+1));return min(c,key=lambda j:abs(a[j]-t)) if len(c) else None
def strict_record_pairs(fix,info,limit):
    # Headerless quality messages: accept only an unambiguous mutual nearest record pair.
    a=[x[0] for x in fix];b=[x[0] for x in info]
    if not mono(a) or not mono(b):return [],dict(reason='nonmonotonic_or_duplicate_record_times',matched=0)
    def unique(x,t):
        j=nearest(x,t)
        if j is None or abs(x[j]-t)>limit:return None
        if any(k!=j and abs(x[k]-t)==abs(x[j]-t) for k in (j-1,j+1) if 0<=k<len(x)):return None
        return j
    pairs=[]
    for i,t in enumerate(a):
        j=unique(b,t)
        if j is not None and unique(a,b[j])==i:pairs.append((i,j))
    return pairs,dict(matched=len(pairs),unmatched_fix=len(a)-len(pairs),unmatched_info=len(b)-len(pairs),record_abs_delta_ns=stats([abs(a[i]-b[j]) for i,j in pairs]))
def quality(fix,info,t,limit):
    pairs,report=strict_record_pairs(fix,info,limit)
    ts=[x[1]['header']['stamp'] for x in fix];valid=[];fixed=[];types=collections.Counter();diags=[[],[],[]]
    for i,j in pairs:
        v=fix[i][1];w=info[j][1];ty=w['fix_type'];types[str(ty)]+=1
        c=v['position_covariance'];d=[c[k] for k in (0,4,8)]
        good=(v['status']['status']>=0 and all(math.isfinite(v[k]) for k in ('latitude','longitude','altitude')) and abs(v['latitude'])<=90 and abs(v['longitude'])<=180 and v['position_covariance_type'] in (2,3) and len(c)==9 and all(math.isfinite(x) for x in c) and min(d)>0 and ty in (5,6))
        if good:
            valid.append(i)
            for j,x in enumerate(d):diags[j].append(x)
            if ty==6:fixed.append(i)
    runs=[]
    for i in fixed:
        if runs and i==runs[-1][-1]+1:runs[-1].append(i)
        else:runs.append([i])
    def stamp_diag(s):
        return dict(inside=sum(s[0]<=v<=s[-1] for v in ts),nearest_abs_ns=stats([abs(s[nearest(s,v)]-v) for v in ts]))
    report.update(fix_count=len(fix),info_count=len(info),header_strictly_increasing=mono(ts),fix_type_histogram=dict(types),finite_quality_candidate_count=len(valid),fixed_only_count=len(fixed),fixed_only_fraction=len(fixed)/len(fix),fixed_gap_ns=stats([ts[b]-ts[a] for a,b in zip(fixed,fixed[1:])]),fixed_runs=[dict(samples=len(a),duration_s=(ts[a[-1]]-ts[a[0]])/1e9) for a in runs],covariance_diagonal_as_reported=[stats(a) for a in diags],fix_header_to_record_ns=stats([x[0]-x[1]['header']['stamp'] for x in fix]),sensor_header_overlap={k:stamp_diag(s) for k,s in t.items()},association_scope='record time only; no independent fix_info measurement time; covariance units convention not independently confirmed')
    return report
def interpolate(t,p,g,maxgap):
    j=np.searchsorted(t,g);j=np.clip(j,1,len(t)-1)
    left=t[j-1];right=t[j]
    ok=(g>=t[0])&(g<=t[-1])&((right-left)<=maxgap)
    f=(g-left)/(right-left)
    return p[j-1]+(p[j]-p[j-1])*f[:,None],ok
def compare(ref,poses,r):
    tracks={'reference':ref,**poses}
    start=max(int(v[0][0]) for v in tracks.values());end=min(int(v[0][-1]) for v in tracks.values())
    step=r['comparison_grid_ns'];g=np.arange(start,end+1,step,dtype=np.int64)
    fit_mask=(g-start)<r['prefix_alignment_ns'];test_mask=~fit_mask
    require(sum(fit_mask)>=100 and sum(test_mask)>=100,'short shared comparison span')
    aligned={};mask=np.ones(len(g),dtype=bool)
    for k,(t,p) in tracks.items():
        aligned[k],ok=interpolate(t,p,g,r['max_interpolation_gap_ns']);mask&=ok
    fit=fit_mask&mask;test=test_mask&mask
    require(sum(fit)>=100 and sum(test)>=100,'inadequate common interpolation coverage')
    y=aligned['reference'];results={}
    n=r['displacement_interval_ns']//step;require(n>0 and n*step==r['displacement_interval_ns'],'interval not on grid')
    for k in poses:
        x=aligned[k];a=x[fit];b=y[fit];xc=a-a.mean(0);yc=b-b.mean(0)
        u,s,v=np.linalg.svd(xc.T@yc)
        ratio=float(s[1]/s[0]) if s[0]>0 else 0.
        if ratio<r['min_secondary_singular_ratio']:
            results[k]=dict(available=False,reason='prefix_motion_rank_deficient',secondary_singular_ratio=ratio);continue
        correction=np.eye(3);correction[2,2]=np.sign(np.linalg.det(u@v));rot=u@correction@v
        pred=(x-a.mean(0))@rot+b.mean(0)
        err=np.linalg.norm(pred-y,axis=1)
        pair=test[n:]&test[:-n]
        dx=np.linalg.norm(x[n:]-x[:-n],axis=1);dy=np.linalg.norm(y[n:]-y[:-n],axis=1)
        results[k]=dict(available=True,secondary_singular_ratio=ratio,fit_samples=int(fit.sum()),held_out_samples=int(test.sum()),prefix_fit_position_residual_m=stats(err[fit]),held_out_position_residual_m=stats(err[test]),held_out_5s_displacement_magnitude_abs_difference_m=stats(np.abs(dx[ pair]-dy[pair])),scale=1.0)
    return dict(scope='conditional INS reference, unregistered body/lever arm; same numeric timestamps, prefix-only rigid position fit, not independent accuracy or SE3 RPE',shared_span_s=(end-start)/1e9,grid_count=len(g),common_valid=int(mask.sum()),prefix_s=r['prefix_alignment_ns']/1e9,tracks=results)
def scan_raw(bag,audit):
    from inspect_semantics import bag_connections,chunks,record,schemas,decode,u32,readn,time_ns
    names={BASE+'gnss_'+a+'/'+k for a in ANT for k in ('fix','fix_info')}|{NAV,DUAL}
    locks=audit['topics'];selected={};seen=set();rows={k:[] for k in names}
    for cid,(topic,typ,md5,definition) in bag_connections(bag).items():
        if topic not in names:continue
        lock=locks[topic];require((typ,md5,hashlib.sha256(definition.encode()).hexdigest())==(lock['type'],lock['md5'],lock['definition_sha256']),'raw schema lock')
        selected[cid]=(topic,typ,schemas(typ,definition)[0]);seen.add(topic)
    require(seen==names,'missing raw GNSS/INS topics')
    for f,end,_ in chunks(bag):
        while (rec:=record(f,end)) is not None:
            h,n=rec
            if h[b'op']!=b'\x02' or u32(h[b'conn']) not in selected:f.seek(n,1);continue
            topic,typ,defs=selected[u32(h[b'conn'])]
            rows[topic].append((time_ns(h[b'time']),decode(typ,defs,readn(f,n))))
    require(all(len(rows[k])==locks[k]['count'] for k in names),'raw topic count mismatch')
    return rows
def nav_track(rows):
    t=[];p=[]
    for _,v in rows:
        t.append(v['header']['stamp']);pos=v['pose']['pose']['position'];p.append([pos[k] for k in ('x','y','z')])
    require(mono(t) and np.isfinite(p).all(),'raw INS trajectory invalid')
    return np.array(t,dtype=np.int64),np.array(p)
def calibration_hints(paths,audit):
    import yaml
    hints=[]
    pattern=re.compile(r'gnss|antenna|lever.?arm|gps',re.I)
    def visit(x,keys,f):
        if isinstance(x,dict):
            for k,v in x.items():
                k=str(k);path=keys+[k]
                if pattern.search(k):hints.append(dict(file=f,key='/'.join(path),kind='numeric_or_structural_candidate' if isinstance(v,(int,float,dict,list)) else 'text_or_topic_candidate'))
                visit(v,path,f)
        elif isinstance(x,list):
            for v in x:visit(v,keys,f)
    for path,p in paths.items():
        if not path.startswith('calibration_files/'):continue
        if path.endswith('.yaml'):visit(yaml.safe_load(p.read_text()),[],P(path).name)
        elif path.endswith('.md'):
            hints.extend(dict(file=P(path).name,line=i,kind='text_candidate') for i,line in enumerate(p.read_text().splitlines(),1) if pattern.search(line))
    edges=sorted(audit['topics']['/tf_static']['static_tf_edges'])
    return dict(locked_calibration_hints=hints,raw_static_tf_edge_count=len(edges),gnss_like_static_tf_edges=[e for e in edges if pattern.search(e)],scope='lexical hints and previous exact-bag TF audit only; no direction/translation accepted as antenna lever arm',lever_arm_qualified=False)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',type=P,default=P('evidence/fpv2-c3c'));a=parser.parse_args()
    a.out.mkdir(parents=True,exist_ok=True);out=a.out.resolve();r=read(HERE/'c3c-request.json');src=read(HERE/'c3a-request.json')
    require(not r['promotion'] and not r['executable_catalog'],'promotion forbidden')
    write(out/'resolved-plan.json',dict(request=r,locked_source=src))
    result=dict(experiment_id=r['experiment_id'],audit_complete=False,algorithm_run=False,independent_accuracy_evaluated=False,gnss_observation_qualified=False,heading_qualified=False,promotion=False,executable_catalog=False)
    sys.path[:0]=[str(HERE.parent),str(HERE.parent/'plugins'),str(HERE.parent.parent)]
    from map_checkpoint import gh_download
    import gdrive
    from inspect_source import members
    from probe import run
    secret=os.environ.pop('GDRIVE_RCLONE_CONFIG','')
    try:
        with tempfile.TemporaryDirectory(prefix='fpv2-c3c-private-') as d:
            tmp=P(d);zips={}
            for k,v in r['artifacts'].items():
                p=tmp/(k+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],v['id'],p,v['digest']);zips[k]=p
            with zipfile.ZipFile(zips['replay_raw']) as raw,zipfile.ZipFile(zips['replay_compact']) as compact,zipfile.ZipFile(zips['semantic_audit']) as prior:
                t,poses=check_replay(raw,compact,r)
                audit=json.loads(member(prior,'bag_audit.json'));q=json.loads(member(prior,'qualification.json'))
                require(q['semantic_audit_pass'] and q['acquisitions']==src['files'],'source audit lock')
            def receipt(files):write(out/'source-receipt.json',dict(provider=src['source']['provider'],files=files))
            paths=gdrive.acquire(src['source'],src['files'],tmp/'download',secret,receipt);del secret
            lock=src['bag'];arc=paths[src['files'][1]['path']]
            require(members(run(['7z','l','-slt','-ba',str(arc)],300).decode())==[dict(path=lock['path'],bytes=lock['bytes'],directory=False)],'archive member mismatch')
            require(shutil.disk_usage(tmp).free>lock['bytes']+1024**3,'unpack disk budget')
            dst=tmp/'extracted';dst.mkdir();run(['7z','x','-y','-spd','-o'+str(dst),str(arc),lock['path']],1200)
            bag=dst/lock['path'];require(bag.is_file() and not bag.is_symlink() and bag.stat().st_size==lock['bytes'] and sha(bag)==lock['sha256'],'raw bag lock mismatch')
            arc.unlink();rows=scan_raw(bag,audit)
            g={a:quality(rows[BASE+'gnss_'+a+'/fix'],rows[BASE+'gnss_'+a+'/fix_info'],t,r['quality_pair_max_record_delta_ns']) for a in ANT}
            dual={}
            for k in ('fix_type','rcv_1_valid','rcv_2_valid','antenna_offsets_valid'):
                dual[k]=dict(collections.Counter(str(v[k]) for _,v in rows[DUAL]))
            write(out/'gnss_audit.json',dict(antennas=g,dual_status_histograms=dual,calibration=calibration_hints(paths,audit),gnss_observation_qualified=False,heading_qualified=False,blockers=['headerless quality association is diagnostic only','antenna lever arm / time semantics not qualified','dual status is not independent calibrated heading','INS reference is not independent of GNSS']))
            ref=parse_tum(paths[src['files'][0]['path']].read_bytes());nav=nav_track(rows[NAV])
            deltas=[abs(int(v)-int(nav[0][nearest(nav[0],v)])) for v in ref[0]]
            evaluation=dict(lio=compare(ref,poses,r),raw_ins=compare(ref,{'raw_ins':nav},r),reference_to_raw_ins_header_nearest_abs_ns=stats(deltas),reference_rows=len(ref[0]),reference_independence='conditional_INS_not_independent_GNSS_truth',header_origin_confirmed=False,accuracy_evaluated=False)
            write(out/'evaluation.json',evaluation)
            result.update(audit_complete=True,quality_pair_counts={a:g[a]['matched'] for a in ANT},fixed_only_counts={a:g[a]['fixed_only_count'] for a in ANT},conditional_comparison_available={k:v['available'] for k,v in evaluation['lio']['tracks'].items()})
    except Exception as e:
        result['failure_type']=type(e).__name__
        # Emit only controlled diagnostic messages; no paths, raw coordinates, credentials.
        if isinstance(e,ValueError) and len(str(e))<140 and re.fullmatch(r'[A-Za-z0-9_ /-]+',str(e)):result['failure_reason']=str(e)
        raise RuntimeError('C3-C audit failed: '+result.get('failure_reason',result['failure_type'])) from None
    finally:write(out/'qualification.json',result)
if __name__=='__main__':main()
