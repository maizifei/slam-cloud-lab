"""C3-D: raw coordinate hypothesis test and independent-reference candidate discovery.
No estimator, pose truth publication, lever-arm inference, or executable admission.
"""
import argparse,collections,hashlib,json,math,os,pathlib,re,shutil,subprocess,sys,tempfile,zipfile
import numpy as np
import reference_audit as a
P=pathlib.Path
HERE=P(__file__).resolve().parent
REQ=HERE/'c3d-request.json'
def llh_ecef(x):
    x=np.asarray(x,dtype=float)
    a.require(x.ndim==2 and x.shape[1]==3 and np.isfinite(x).all() and np.all(np.abs(x[:,0])<=90) and np.all(np.abs(x[:,1])<=180),'invalid LLH hypothesis')
    lat,lon=np.radians(x[:,0]),np.radians(x[:,1]);h=x[:,2];s=np.sin(lat);c=np.cos(lat);e2=.00669437999014
    n=6378137/np.sqrt(1-e2*s*s)
    return np.column_stack([(n+h)*c*np.cos(lon),(n+h)*c*np.sin(lon),(n*(1-e2)+h)*s])
def enu(ecef,origin_llh):
    la,lo=np.radians(origin_llh[:2]);s,c=np.sin(la),np.cos(la);sl,cl=np.sin(lo),np.cos(lo)
    R=np.array([[-sl,cl,0],[-s*cl,-s*sl,c],[c*cl,c*sl,s]])
    return (ecef-llh_ecef(np.array([origin_llh]))[0])@R.T
def geodetic_candidates(nav):
    out={}
    for name,order in [('x_lat_y_lon_z_alt',(0,1,2)),('x_lon_y_lat_z_alt',(1,0,2))]:
        try:out[name]=llh_ecef(nav[:,order])
        except ValueError:pass
    if np.all((np.linalg.norm(nav,axis=1)>6_000_000)&(np.linalg.norm(nav,axis=1)<7_000_000)):out['xyz_ecef_m']=nav
    return out
def coordinate_audit(nav,fixes,r):
    nt,np_=nav;models=geodetic_candidates(np_);report={};valid=[]
    gate=r['coordinate_gate'];gs={}
    for ant,(t,p) in fixes.items():
        ecef=llh_ecef(p);pairs=[(i,a.nearest(nt,int(v))) for i,v in enumerate(t)]
        pairs=[(i,j) for i,j in pairs if j is not None and abs(int(t[i])-int(nt[j]))<=gate['max_nearest_header_ns']]
        gs[ant]=(ecef,pairs)
    for name,v in models.items():
        ant_report={}
        for ant,(ecef,pairs) in gs.items():
            d=[float(np.linalg.norm(ecef[i]-v[j])) for i,j in pairs]
            ant_report[ant]=dict(matched=len(pairs),navigation_to_raw_antenna_distance_m=a.stats(d))
        passed=all(x['matched']>=gate['min_matched_per_antenna'] and x['navigation_to_raw_antenna_distance_m']['p95']<=gate['max_p95_distance_m'] for x in ant_report.values())
        report[name]=dict(antennas=ant_report,physical_proximity_gate_pass=passed)
        if passed:valid.append(name)
    choice=valid[0] if len(valid)==1 else None
    return dict(hypotheses=report,unique_physical_candidate=choice,qualified_coordinate_contract=False,scope='position fields tested against time-nearest GNSS geodetic locations; diagnostic proximity only, no proof of source independence, precise lever arm or clock'),models.get(choice)
def fix_track(rows):
    t=[];p=[]
    for _,v in rows:
        q=[v[k] for k in ('latitude','longitude','altitude')]
        if all(math.isfinite(x) for x in q) and abs(q[0])<=90 and abs(q[1])<=180 and v['status']['status']>=0:
            t.append(v['header']['stamp']);p.append(q)
    a.require(a.mono(t),'invalid GNSS time ordering')
    return np.array(t,dtype=np.int64),np.array(p)
def meta_shape(paths):
    import yaml
    hints=[]
    for name,p in paths.items():
        if not name.endswith('.yaml'):continue
        doc=yaml.safe_load(p.read_text())
        def walk(v,k):
            if isinstance(v,dict):
                for x,y in v.items():
                    key=k+[str(x)]
                    if re.search(r'gnss|antenna|lever.?arm|gps',str(x),re.I):hints.append(dict(file=P(name).name,key='/'.join(key),shape=type(y).__name__,children=sorted(str(i) for i in y)[:20] if isinstance(y,dict) else None,number_count=len(y) if isinstance(y,list) and all(isinstance(n,(int,float)) for n in y) else None))
                    walk(y,key)
            elif isinstance(v,list):
                for i in v:walk(i,k)
        walk(doc,[])
    return hints
def fetch_zip(spec,tmp):
    from map_checkpoint import gh_download
    p=tmp/(str(spec['id'])+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],spec['id'],p,spec['digest']);return p
def parking(r,src,tmp,out,secret):
    import gdrive
    from inspect_source import members
    from probe import run
    with zipfile.ZipFile(fetch_zip(r['source_artifact'],tmp)) as z:
        q=json.loads(a.member(z,'qualification.json'));plan=json.loads(a.member(z,'resolved-plan.json'))
        a.require(q['experiment_id']=='V2-P1-06-C3-C' and q['audit_complete'] and not q['gnss_observation_qualified'] and plan['locked_source']==src,'C3-C provenance')
    with zipfile.ZipFile(fetch_zip(r['semantic_artifact'],tmp)) as z:
        audit=json.loads(a.member(z,'bag_audit.json'));q=json.loads(a.member(z,'qualification.json'))
        a.require(q['semantic_audit_pass'] and q['acquisitions']==src['files'],'C2-B source audit lock')
    def receipt(files):a.write(out/'source-receipt.json',dict(provider=src['source']['provider'],files=files))
    paths=gdrive.acquire(src['source'],src['files'],tmp/'download',secret,receipt);del secret
    lock=src['bag'];arc=paths[src['files'][1]['path']]
    a.require(members(run(['7z','l','-slt','-ba',str(arc)],300).decode())==[dict(path=lock['path'],bytes=lock['bytes'],directory=False)],'archive member mismatch')
    a.require(shutil.disk_usage(tmp).free>lock['bytes']+r['min_reserve_bytes'],'unpack disk budget')
    dst=tmp/'extracted';dst.mkdir();run(['7z','x','-y','-spd','-o'+str(dst),str(arc),lock['path']],1200)
    bag=dst/lock['path'];a.require(bag.is_file() and not bag.is_symlink() and bag.stat().st_size==lock['bytes'] and a.sha(bag)==lock['sha256'],'raw bag lock mismatch')
    arc.unlink();rows=a.scan_raw(bag,audit)
    nav=a.nav_track(rows[a.NAV]);fixes={k:fix_track(rows[a.BASE+'gnss_'+k+'/fix']) for k in a.ANT}
    co,converted=coordinate_audit(nav,fixes,r)
    co['nav_header_frames']=dict(collections.Counter(v['header']['frame_id'] for _,v in rows[a.NAV]))
    co['nav_child_frames']=dict(collections.Counter(v['child_frame_id'] for _,v in rows[a.NAV]))
    co['calibration_key_shapes']=meta_shape(paths)
    co['scope_note']='raw numeric coordinates never interpreted as metres; only uniquely supported LLH/ECEF hypothesis transformed into local metric ENU'
    ref=a.parse_tum(paths[src['files'][0]['path']].read_bytes())
    if converted is not None:
        metric=enu(converted,fixes['left'][1][0])
        co['metric_nav_path_length_m']=float(np.linalg.norm(np.diff(metric,axis=0),axis=1).sum())
        e=a.compare(ref,{'metric_nav_hypothesis':(nav[0],metric)},a.read(HERE/'c3c-request.json'))
        co['conditional_reference_comparison']=e
    else:co['conditional_reference_comparison']=dict(available=False,reason='no_unique_physical_coordinate_hypothesis')
    a.write(out/'evaluation.json',co)
    return dict(audit_complete=True,coordinate_hypothesis=co['unique_physical_candidate'],coordinate_contract_qualified=False,gnss_observation_qualified=False,heading_qualified=False,independent_accuracy_evaluated=False)
def known_lock(inventory,lock):
    a.require(inventory['logical_root']=='FusionPortableV2_dataset_release' and len(inventory['listings'])==1,'inventory scope changed')
    rows=[v for v in inventory['listings'][0]['items'] if v['path']==lock['path'] and not v['directory']]
    a.require(len(rows)==1 and all(rows[0][k]==lock[k] for k in ('path','bytes','md5')),'inventory source lock changed')
def discover_copy(conf,src,lock,dst,reserve):
    import gdrive
    from probe import run
    a.require(0<lock['bytes']<=12*1024**3 and re.fullmatch('[a-f0-9]{32}',lock['md5']),'discovery budget or MD5 invalid')
    a.require(shutil.disk_usage(dst.parent).free>lock['bytes']+reserve,'download disk budget')
    remote=src['remote']+':'+gdrive.relative(src['dataset_directory'])+'/'+gdrive.relative(lock['path'])
    run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','3','--contimeout','15s','--timeout','90s','copyto',remote,str(dst)],3600)
    a.require(dst.is_file() and not dst.is_symlink() and dst.stat().st_size==lock['bytes'] and gdrive.digest(dst,'md5')==lock['md5'],'discovery size or MD5 mismatch')
    return dict(lock,sha256=a.sha(dst))
def transition(r,src,tmp,out,secret):
    import gdrive
    from probe import run
    from inspect_source import members,ros1,reference
    with zipfile.ZipFile(fetch_zip(r['inventory_artifact'],tmp)) as z:inv=json.loads(a.member(z,'inventory.json'))
    files=r['transition_locks'];seq=r['transition_sequence']
    a.require(seq=='ugv_transition01' and {v['path'] for v in files}=={f'sensor_data/{seq}.7z',f'groundtruth/traj/{seq}.txt'},'unexpected discovery sequence')
    for v in files:known_lock(inv,v)
    conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(gdrive.config(secret,src['source']['remote']));del secret
    verified=[];paths={}
    # First recover small reference; then download sensor archive only if budget allows.
    try:
        for i,lock in enumerate(sorted(files,key=lambda x:x['bytes'])):
            dst=tmp/('source-'+str(i)+P(lock['path']).suffix)
            verified.append(discover_copy(conf,src['source'],lock,dst,r['min_reserve_bytes']));paths[lock['path']]=dst
            a.write(out/'source-receipt.json',dict(provider=src['source']['provider'],source_inventory=r['inventory_artifact'],files=verified))
            if dst.suffix=='.txt':a.write(out/'evaluation.json',dict(reference=reference(dst),reference_independence='candidate_only_unverified',pose_frame='unknown'))
    finally:conf.unlink(missing_ok=True)
    arc=paths[f'sensor_data/{seq}.7z'];ref=paths[f'groundtruth/traj/{seq}.txt']
    entries=members(run(['7z','l','-slt','-ba',str(arc)],300).decode())
    a.write(out/'archive_members.json',dict(experiment_id='V2-P1-06-C3-D2',entries=entries))
    bags=[x for x in entries if not x['directory'] and P(x['path']).suffix.lower()=='.bag']
    total=sum(x['bytes'] for x in bags);free=shutil.disk_usage(tmp).free
    a.write(out/'disk-budget.json',dict(extract_bytes=total,free_bytes=free,reserve=r['min_reserve_bytes'],max_extract_bytes=r['max_extract_bytes'],selected=len(bags),archive_bytes=arc.stat().st_size))
    a.require(0<len(bags)<=r['max_bag_files'] and total<=r['max_extract_bytes'] and free>total+r['min_reserve_bytes'],'transition extraction budget')
    dst=tmp/'extracted';dst.mkdir();reports=[]
    for b in bags:
        run(['7z','x','-y','-spd','-o'+str(dst),str(arc),b['path']],3600)
        p=dst/b['path'];a.require(p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(dst.resolve()) and p.stat().st_size==b['bytes'],'extracted member mismatch')
        topics=ros1(p);reports.append(dict(path=b['path'],bytes=b['bytes'],sha256=a.sha(p),topics=topics,format='ros1_bag_v2',record_time_only=True))
        a.write(out/'bag_audit.json',dict(experiment_id='V2-P1-06-C3-D2',bag_reports=reports,payload_semantics_qualified=False))
        p.unlink()
    refo=reference(ref);reft=[]
    for line in ref.read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#'):continue
        try:reft.append(a.exact_ns(line.replace(',',' ').split()[0]))
        except (ValueError,ArithmeticError):pass
    topics=[t for bag in reports for t in bag['topics']]
    overlap={}
    for t in topics:
        if 'imu' in t['topic'].lower() or 'points' in t['topic'].lower() or 'fix' in t['topic'].lower():
            overlap[t['topic']]=dict(records=t['count'],reference_numeric_seconds_inside_bag_record_window=sum(t['first_record_ns']<=n<=t['last_record_ns'] for n in reft))
    a.write(out/'evaluation.json',dict(reference=refo,numeric_seconds_overlap_diagnostic=overlap,reference_independence='laser tracker candidate per release documentation, actual frame and independence not yet qualified',pose_frame='unknown',time_semantics='unknown; bag record numeric overlap not sensor clock proof'))
    return dict(discovery_pass=True,sequence=seq,raw_archive_complete=True,bag_reports=len(reports),reference_rows=refo['numeric_rows'],independent_reference_qualified=False,gnss_observation_qualified=False)
def main():
    p=argparse.ArgumentParser();p.add_argument('--arm',choices=['parking','transition'],required=True);p.add_argument('--out',type=P,required=True);x=p.parse_args()
    out=x.out.resolve();out.mkdir(parents=True,exist_ok=True);r=a.read(REQ);src=a.read(HERE/'c3a-request.json')
    a.require(not r['promotion'] and not r['executable_catalog'],'promotion forbidden')
    exp='V2-P1-06-C3-D1' if x.arm=='parking' else 'V2-P1-06-C3-D2'
    result=dict(experiment_id=exp,audit_complete=False,algorithm_run=False,promotion=False,executable_catalog=False)
    a.write(out/'resolved-plan.json',dict(experiment_id=exp,request=r,source=src if x.arm=='parking' else src['source']))
    sys.path[:0]=[str(HERE.parent),str(HERE.parent/'plugins'),str(HERE.parent.parent)]
    secret=os.environ.pop('GDRIVE_RCLONE_CONFIG','')
    try:
        with tempfile.TemporaryDirectory(prefix='fpv2-c3d-private-') as td:
            result.update((parking if x.arm=='parking' else transition)(r,src,P(td),out,secret));result['audit_complete']=True
    except Exception as e:
        result['failure_type']=type(e).__name__
        if type(e).__name__ in ('ValueError','ProbeFailure') and re.fullmatch(r'[A-Za-z0-9_ /=-]{1,150}',str(e)):result['failure_reason']=str(e)
        raise RuntimeError('C3-D diagnostic failed: '+result.get('failure_reason',result['failure_type'])) from None
    finally:a.write(out/'qualification.json',result)
if __name__=='__main__':main()
