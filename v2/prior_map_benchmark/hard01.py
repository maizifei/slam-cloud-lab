"""D04: match native timestamps one-to-one before any controlled perturbations."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import csv,hashlib,math,json,shutil,sqlite3,struct,subprocess,tempfile,zipfile
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import HERE,read,digest,MODES
from controlled import head,lidar,stream,write_pcd,run_config
from bags import gt_rows
URL='https://zenodo.org/records/10122133/files/'
def acquire_one(tmp,name,lock):
    path=tmp/name
    subprocess.run(['curl','-fsSL','--retry','1','--max-time','1070','--max-filesize','2400000000',URL+name+'?download=1','-o',str(path)],check=True)
    assert path.stat().st_size==lock['size']
    with path.open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()==lock['sha256']
    print(name,'verified',flush=True)
    return path
def unpack(tmp,idx,lock):
    name='outdoor_hard_01'+idx+'.zip'
    path=acquire_one(tmp,name,lock[name])
    f=tmp/(idx+'.db3')
    with zipfile.ZipFile(path) as z:
        files=[x for x in z.infolist() if x.filename.endswith('.db3') and not x.filename.startswith('__')]
        assert len(files)==1 and files[0].file_size<9000000000
        with z.open(files[0]) as r,f.open('wb') as w:shutil.copyfileobj(r,w)
    path.unlink()
    return f
def headers(paths,name):
    ret=[]
    for path in paths:
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            db.execute('PRAGMA trusted_schema=OFF')
            for (b,) in db.execute("SELECT substr(data,5,8) FROM messages JOIN topics ON messages.topic_id=topics.id WHERE topics.name=? ORDER BY timestamp,messages.id",(name,)):
                t,n=struct.unpack('<iI',b);ret.append(t*10**9+n)
    return np.array(ret,dtype=np.int64)
def pair(a,b,tol=1_000_000):
    assert min(len(a),len(b))>1 and np.all(np.diff(a)>0) and np.all(np.diff(b)>0)
    j=np.searchsorted(b,a).clip(1,len(b)-1)
    j-= (abs(a-b[j-1])<=abs(a-b[j])).astype(int)
    dt=b[j]-a
    ok=abs(dt)<=tol
    assert len(set(j[ok]))==int(ok.sum())
    out=dict(n=len(a),matched=int(ok.sum()),missing=int((~ok).sum()),unused_target=int(len(b)-ok.sum()),
             counts_within_ns={str(t):int((abs(dt)<=t).sum()) for t in (0,500,1000,10000,100000,1000000)},
             signed_ns_p0_p50_p100=np.percentile(dt[ok],[0,50,100]).tolist() if ok.any() else [])
    return np.where(ok,j,-1),out
def execute(tmp,out,d):
    history=read(HERE/'evidence/hard01.json')
    assets=read(HERE/'D04.json')['files']
    with ThreadPoolExecutor(2) as pool:
        fs=[pool.submit(unpack,tmp,k,history) for k in ('a','b')]
        gz=acquire_one(tmp,'gt.zip',history['gt.zip'])
        with zipfile.ZipFile(gz) as z:gt=gt_rows(z.read('gt/traj_lidar_outdoor_hard_01.txt'))
        m='map_outdoor_hard.ply';mf=acquire_one(tmp,m,assets[m])
        paths=[f.result() for f in fs]
    ref=np.array([t for t,q in gt],dtype=np.int64)
    pc=headers(paths,'/livox/points');livox=headers(paths,'/livox/lidar')
    assert (len(pc),len(livox),len(ref))==(5147,5225,5147)
    g,d['points_to_reference']=pair(pc,ref)
    h,d['points_to_custom']=pair(pc,livox)
    _,d['custom_to_reference']=pair(livox,ref)
    d['audit_complete']=True
    with (out/'header_pairs.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['pc2_ns','gt_ns','custom_ns'])
        for s,i,j in zip(pc,g,h):w.writerow([s,ref[i] if i>=0 else '',livox[j] if j>=0 else ''])
    print(json.dumps(d),flush=True)
    assert d['points_to_reference']['matched']>=.98*len(pc)
    header,points=mf.read_bytes().split(b'end_header\n',1)
    assert b'format binary_little_endian' in header and len(points)==assets[m]['vertices']*12
    write_pcd(tmp/'map.pcd',np.frombuffer(points,dtype='<f4').reshape(-1,3))
    selected={int(livox[j]):(i,gt[k][1]) for i,(j,k) in enumerate(zip(h,g)) if i%20==0 and j>=0 and k>=0 and abs(int(livox[j])-int(ref[k]))<=1000000}
    ts=[];omega=[]
    for b in stream(paths,'Imu'):
        t,pos=head(b);ts.append(t);omega.append(struct.unpack_from('<ddd',b,pos+8*(4+9)))
    ts=np.array(ts);omega=np.array(omega)
    assert np.all(np.diff(ts)>0) and np.isfinite(omega).all()
    jobs=[];truth={};counts={'candidates':len(selected),'sampled':len(pc[::20]),'imu_gap':0,'timestamp_or_shape':0,'sparse':0}
    for b in stream(paths,'CustomMsg'):
        t,_=head(b)
        if t not in selected:continue
        try:_,tb,points,dt,span=lidar(b)
        except (AssertionError,struct.error,ValueError):
            counts['timestamp_or_shape']+=1;continue
        if abs(tb-t)>1_000_000:
            counts['timestamp_or_shape']+=1;continue
        a=np.searchsorted(ts,t,side='right')-1;bidx=np.searchsorted(ts,t+span)
        if a<0 or bidx>=len(ts) or bidx<=a or np.max(np.diff(ts[a:bidx+1]))>20_000_000:
            counts['imu_gap']+=1;continue
        if len(points)<250:counts['sparse']+=1;continue
        w=omega[a:bidx+1].mean(axis=0)
        z=R.from_rotvec((dt*1e-9)[:,None]*w[None,:]).apply(points)
        i,p=selected[t];truth[t]=np.array(p)
        f=tmp/f'q{i}.pcd';write_pcd(f,z)
        j=len(jobs);alpha=(j%8)*np.pi/4
        pt=truth[t][:3]+.30*np.array([np.cos(alpha),np.sin(alpha),0])
        q=(R.from_euler('z',5 if (j//8)%2==0 else -5,degrees=True)*R.from_quat(p[3:])).as_quat()
        jobs.append(' '.join(['offset',str(t),str(f)]+[format(x,'.17g') for x in np.r_[pt,q]]))
    counts.update(used=len(jobs))
    d['query']=counts;print(counts,flush=True)
    assert len(jobs)>=50 and len(jobs)==len(truth)
    tape=tmp/'requests.txt';tape.write_text('\n'.join(jobs)+'\n')
    run_config(d,tmp,out,tape,truth,counts,'D04',MODES)
    d.pop('trials');d['complete']=True
if __name__=='__main__':
    out=Path('evidence');out.mkdir(exist_ok=True)
    d=dict(dataset='D04',track='controlled only. gyro rotation to scan header, no lever calibration. Reference + 0.30 m and +/-5 deg yaw',
        audit_complete=False,complete=False,reference_generated_seeds=True,promotion=False,formal_accuracy=False,
        gt_used_in_query_deskew=False,online=False,independent_map_provenance_verified=False)
    try:
        with tempfile.TemporaryDirectory() as t:execute(Path(t),out,d)
    finally:(out/'D04.json').write_text(json.dumps(d,indent=2)+'\n')
