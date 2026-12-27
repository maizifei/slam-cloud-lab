"""B1 only. Explicit reference-derived initial perturbations. Never used as live fusion."""
from pathlib import Path
from bisect import bisect_left
import csv,json,os,sqlite3,struct,sys,tempfile,math
import numpy as np
from scipy.spatial.transform import Rotation as R
from bags import jeplo, koide, acquire
from prepare import MODES, pose, digest, HERE, read
from run import run_one

def align(n,a):return (n+a-1)//a*a
def head(data):
    assert data[:2]==b'\x00\x01'
    sec,ns,ls=struct.unpack_from('<iII',data,4)
    assert 0<ls<1024 and ns<10**9
    return sec*10**9+ns,4+align(12+ls,8)
def lidar(data):
    t,h=head(data)
    tb,n,_,count=struct.unpack_from('<QIII',data,h)
    assert n==count and n>0 and 20*n-1<=len(data)-h-20<=20*n+4
    v=np.ndarray((n,),dtype=np.dtype([('dt','<u4'),('xyz','<f4',3),('rgb','u1',3)]),buffer=data,offset=h+20,strides=(20,))
    dt=v['dt'].astype(np.int64)
    assert 0<=dt.min()<=dt.max()<160000000
    p=v['xyz'].astype(float)
    r2=(p*p).sum(axis=1)
    keep=(r2>.8**2)&(r2<50.**2)&np.isfinite(p).all(axis=1)
    return t,int(tb),p[keep],dt[keep],int(dt.max())

def stream(paths,typ):
    for path in paths:
        db=sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
        db.execute('PRAGMA trusted_schema=OFF')
        ids=list(db.execute('SELECT id FROM topics WHERE type LIKE ?',('%/'+typ,)))
        assert len(ids)==1
        for (d,) in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id',ids[0]):
            yield d
        db.close()
def write_pcd(path,p):
    xyz=np.asarray(p,dtype='<f4')
    assert xyz.ndim==2 and xyz.shape[1]==3 and np.isfinite(xyz).all()
    with path.open('wb') as f:
        f.write(('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'%(len(p),len(p))).encode())
        f.write(xyz.tobytes())
class Ref:
    def __init__(self,gt,limit_ns):
        self.t=np.array([a for a,_ in gt],dtype=np.int64)
        self.v=np.array([v for _,v in gt])
        assert np.all(np.diff(self.t)>0) and self.v.shape==(len(gt),7)
        self.valid=np.isfinite(self.v).all(axis=1)&(np.abs(np.linalg.norm(self.v[:,3:],axis=1)-1)<.01)
        self.limit=limit_ns
    def continuous(self,start,end):
        a=int(np.searchsorted(self.t,start,side='right'))-1
        b=int(np.searchsorted(self.t,end))
        return a>=0 and b<len(self.t) and self.valid[a:b+1].all() and np.all(np.diff(self.t[a:b+1])<=self.limit)
    def at(self,ts):
        j=np.searchsorted(self.t,ts).clip(1,len(self.t)-1)
        alpha=((ts-self.t[j-1])/(self.t[j]-self.t[j-1]))[:,None]
        a=self.v[j-1]; b=self.v[j].copy()
        b[(a[:,3:]*b[:,3:]).sum(axis=1)<0,3:]*=-1
        p=a*(1-alpha)+alpha*b
        return R.from_quat(p[:,3:]),p[:,:3]
def build_map(paths,gt,tmp):
    ref=Ref(gt,30000000)
    xyz=[];counts=[0,0,0]
    for i,d in enumerate(stream(paths,'CustomMsg')):
        if i%4:continue
        counts[0]+=1
        t,tb,p,dt,span=lidar(d)
        if not ref.continuous(t,t+span):counts[1]+=1;continue
        rot,trans=ref.at(t+dt)
        xyz.append((rot.apply(p)+trans).astype('f4'))
        counts[2]+=1
    assert counts[2]>100
    raw=np.vstack(xyz);del xyz
    # Bounded 5 cm voxel moments. No query scans are read by this stage.
    k=np.floor(raw/.05).astype(np.int64)
    k-=k.min(axis=0)
    code=(k[:,0]*(k[:,1].max()+1)+k[:,1])*(k[:,2].max()+1)+k[:,2]
    unique,inv,ns=np.unique(code,return_inverse=True,return_counts=True)
    m=np.column_stack([np.bincount(inv.ravel(),weights=c)/ns for c in raw.T])
    write_pcd(tmp/'map.pcd',m)
    return dict(map_raw_points=len(raw),map_points=len(m),sampled=counts[0],rejected_time_gap=counts[1],used_scans=counts[2],source='EIL_Mix + mapping-session mocap, 5 cm')
def query(paths,gt,tmp,koide_track,profiles=False):
    ref=Ref(gt,150000000 if koide_track else 30000000)
    gyro_t=[];gyro_w=[]
    for data in stream(paths,'Imu'):
        t,h=head(data)
        gyro_t.append(t)
        gyro_w.append(struct.unpack_from('<ddd',data,h+8*(4+9)))
    gyro_t=np.array(gyro_t);gyro_w=np.array(gyro_w)
    assert np.isfinite(gyro_w).all() and np.all(np.diff(gyro_t)>0)
    counts=dict(sampled=0,gt_gap=0,imu_gap=0,sparse=0)
    jobs=[];truth={};offset=[];spans=[]
    alt={k:[] for k in ('zero','translation','yaw')}
    if profiles:
        from scipy.spatial import cKDTree
        cloud=np.frombuffer((tmp/'map.pcd').read_bytes().split(b'DATA binary\n',1)[1],dtype='<f4').reshape(-1,3)
        tree=cKDTree(cloud);checks=[]
    lever=np.array([0.,0.,0.] if koide_track else [.011,.02329,-.04412])
    for i,data in enumerate(stream(paths,'CustomMsg')):
        if i%10:continue
        counts['sampled']+=1
        t,tb,p,dt,span=lidar(data)
        offset.append(tb-t);spans.append(span)
        mid=t+span//2
        if not ref.continuous(mid,mid):counts['gt_gap']+=1;continue
        a=np.searchsorted(gyro_t,t,side='right')-1;b=np.searchsorted(gyro_t,t+span)
        if a<0 or b>=len(gyro_t) or b<=a or np.max(np.diff(gyro_t[a:b+1]))>20000000:
            counts['imu_gap']+=1;continue
        if len(p)<250:counts['sparse']+=1;continue
        # Per-scan mean gyro, constant angular velocity. No GT translations used for deskew.
        w=gyro_w[a:b+1].mean(axis=0)
        z=R.from_rotvec(((dt-span//2)*1e-9)[:,None]*w[None,:]).apply(p-lever)+lever
        scan=tmp/f'scan-{i:05d}.pcd';write_pcd(scan,z)
        rot,trans=ref.at(np.array([mid]))
        truth[mid]=np.r_[trans[0],rot.as_quat()[0]]
        # Deterministic 0.30 m in map XY and 5 degrees yaw. Intentionally synthetic.
        k=len(jobs);alpha=(k%8)*np.pi/4
        pt=trans[0]+.30*np.array([np.cos(alpha),np.sin(alpha),0])
        q=(R.from_euler('z',5 if (k//8)%2==0 else -5,degrees=True)*rot[0]).as_quat()
        jobs.append(' '.join(['offset',str(mid),str(scan)]+[format(x,'.17g') for x in np.r_[pt,q]]))
        if profiles:
            ds=tree.query(rot[0].apply(z[::5])+trans[0])[0]
            dt0=np.array([.3,0,0])
            ds2=tree.query(rot[0].apply(z[::5])+trans[0]+dt0)[0]
            checks.append([float((ds<=.10).mean()),float((ds2<=.10).mean()),float(np.median(ds)),float(np.linalg.norm(w))])
            for name,xyz,qq in [('zero',trans[0],truth[mid][3:]),('translation',pt,truth[mid][3:]),('yaw',trans[0],q)]:
                alt[name].append(' '.join([name,str(mid),str(scan)]+[format(x,'.17g') for x in np.r_[xyz,qq]]))
    if profiles:
        counts['check_order']=['overlap_gt_10cm','overlap_shift_x30cm_10cm','median_nn_gt_m','mean_gyro_norm_rad_s']
        counts['check_p10_p50_p90']=np.percentile(checks,[10,50,90],axis=0).tolist()
        for name,lines in alt.items():
            (tmp/(name+'.txt')).write_text('\n'.join(lines)+'\n')
    assert len(truth)==len(jobs) and len(jobs)>=50
    task=tmp/'query.txt';task.write_text('\n'.join(jobs)+'\n')
    counts.update(used=len(jobs),timebase_minus_header_ns=[int(min(offset)),int(max(offset))],median_span_ns=int(np.median(spans)),gyro_peak_rad_s=float(np.linalg.norm(gyro_w,axis=1).max()))
    return task,truth,counts
def test(track,data,tmp,output):
    koide_track=track=='D04'
    if not koide_track:
        a={};files,gt=jeplo('EIL_Mix',tmp,a)
        data['mapping']=build_map(files,gt,tmp)
        b={};paths,gt=jeplo('EIL_Box',tmp,b)
        data.update(input_hashes={'map_session':a,'query_session':b})
    else:
        paths,gt=koide(tmp,data)
        key='map_outdoor_hard.ply'
        f=tmp/key
        meta=acquire('https://zenodo.org/records/10122133/files/'+key+'?download=1',f,sha=read('D04.json')['files'][key]['sha256'])
        header,points=f.read_bytes().split(b'end_header\n',1)
        assert b'format binary_little_endian' in header
        n=read('D04.json')['files'][key]['vertices']
        assert len(points)==n*12
        write_pcd(tmp/'map.pcd',np.frombuffer(points,dtype='<f4').reshape(n,3))
        data['mapping']=dict(map_points=n,source=key,sha256=meta['sha256'])
    profiles=track=='D03' and os.environ.get('PROFILE_GRID')=='1'
    task,truth,counts=query(paths,gt,tmp,koide_track,profiles)
    if profiles:
        data['experiment']='B1 sensitivity controls (0/0, .30 m/0, 0/5 deg, .30 m/5 deg)'
        for label in ['zero','translation','yaw','combined']:
            if label!='combined':now=tmp/(label+'.txt')
            else:now=task
            run_config(data,tmp,output,now,truth,counts,track+'_'+label,MODES if label=='zero' else ['K1','K1plain','K2'])
        data.pop("methods")
        return
    run_config(data,tmp,output,task,truth,counts,track,MODES)
def run_config(data,tmp,output,task,truth,counts,track,modes,*,leaf10=False,binary_lock=None):
    data['query']=counts;data['map_sha256']=digest(tmp/'map.pcd')
    print('coverage',counts,flush=True)
    binary=Path(os.environ['RUNNER_TEMP'])/'pm/match'
    assert digest(binary)==(binary_lock or read(HERE/'replay-request.json')['binary_sha256'])
    cpu=min(os.sched_getaffinity(0));data['binary_sha256']=digest(binary)
    data['methods']={}
    data.setdefault('trials',{})[track]=data['methods']
    stats=[]
    for mode in modes:
        csv_file=tmp/(mode+'.csv')
        evidence=run_one(binary,tmp/'map.pcd',task,csv_file,mode,cpu,leaf10=leaf10)
        samples=[]
        for r in csv.DictReader(csv_file.open()):
            t=int(r['ns'])
            estimate=pose([float(r[k]) for k in 'x y z qx qy qz qw'.split()])
            reference=pose(truth[t])
            e=estimate[:3,3]-reference[:3,3]
            xy=float(np.linalg.norm(e[:2]));angle=float(np.degrees(R.from_matrix(reference[:3,:3].T@estimate[:3,:3]).magnitude()))
            accepted=int(r['accepted'])
            samples.append(dict(mode=mode,ns=str(t),finite=int(r['finite']),basic=int(r['basic']),accepted=accepted,planes=int(r['planes']),
                xy_m=xy,z_m=e[2],angle_deg=angle,wall_ms=float(r['wall_ms']),cpu_ms=float(r['cpu_ms']),
                correct=int(accepted and xy<=.15 and angle<=2),danger=int(accepted and (xy>.30 or angle>5))))
        stats.extend(samples)
        for name in ['accepted','correct','danger','basic','finite']:evidence[name]=sum(s[name] for s in samples)
        for name in ['xy_m','angle_deg','wall_ms','cpu_ms']:
            v=[s[name] for s in samples if s['finite'] or name.endswith('_ms')]
            evidence[name]=[round(float(x),6) for x in np.percentile(v,[50,95])]
        data['methods'][mode]=evidence
    with (output/(track+'.csv')).open('w') as f:
        w=csv.DictWriter(f,fieldnames=samples[0].keys());w.writeheader();w.writerows(stats)
def main(track):
    out=Path('evidence');out.mkdir(exist_ok=True)
    d=dict(dataset=track,experiment='B1 reference perturbation',reference_generated_seeds=True,
       formal_accuracy=False,online=False,promotion=False,gt_used_in_query_deskew=False,query_rotation_only=True,
       complete=False,world_frame_independence_verified=False)
    try:
        with tempfile.TemporaryDirectory() as tmp:test(track,d,Path(tmp),out)
        d['complete']=True
    finally:(out/(track+'.json')).write_text(json.dumps(d,indent=2)+'\n')
if __name__=='__main__':main(sys.argv[1])
