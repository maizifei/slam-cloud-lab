"""Map-5-H: reference-assisted geometry diagnostics, never a production pose tape.
Use exact source-only map and real raw scans; one declared pose-frame hypothesis.
Optional FPV2 fixed/feedback LIO propagation after first successful reference-assisted anchor.
"""
import collections,csv,json,math,os,re,subprocess,sys,tempfile,time
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2e'))
from guard import GuardModels,solve_guard,split,g
from geometry import support,delta
sys.path.insert(0,str(U/'p3ar1'));import receipt
sys.path.insert(0,str(U/'map5d'));import mag_inventory as inv
def read(p):return receipt.read(p)
def write(p,x):receipt.write(p,x)
def stamp(s):
    d=Decimal(s);return int(d if abs(d)>Decimal('1e15') else d*Decimal('1e9'))
def normalized(s):return re.sub(r'[^a-z0-9]','',s.strip().lower())
def trajectory(path,kind,out):
    lines=[x.strip() for x in path.read_text(encoding='utf-8-sig').splitlines() if x.strip()]
    # Named CSV preferred. Only explicit XYZ/XYZW or documented TUM-style
    # eight-column order; no searching orientations to maximize alignment.
    if kind=='mag_csv':
        rows=list(csv.reader(lines));head=[normalized(x) for x in rows[0]]
        write(out/'reference-schema.json',dict(format=kind,header=rows[0] if any(not re.fullmatch(r'[+\-0-9.eE]+',x.strip()) for x in rows[0]) else None,columns=len(rows[0])))
        def ix(names):
            found=[i for i,x in enumerate(head) if x in names]
            assert len(found)==1,(head,names);return found[0]
        try:
            float(rows[0][0])
        except ValueError:
            inds=[ix({'timestamp','timestampns','timestamps','timestampsec','time','timens','stamp','stampns','t','ts','nanoseconds'}),
                ix({'x','tx','px','posx','positionx','easting','utm_x','utmx'}),
                ix({'y','ty','py','posy','positiony','northing','utmy'}),
                ix({'z','tz','pz','posz','positionz','altitude','utmz'}),
                ix({'qx','quaternionx','orientationx','rotqx'}),ix({'qy','quaterniony','orientationy','rotqy'}),
                ix({'qz','quaternionz','orientationz','rotqz'}),ix({'qw','quaternionw','orientationw','rotqw'})]
            raw=[[r[i] for i in inds] for r in rows[1:] if r]
            schema='named CSV position XYZ quaternion XYZW'
        else:
            assert len(rows[0])==8,'unknown headerless CSV format'
            raw=rows;schema='headerless eight-column timestamp XYZ XYZW hypothesis'
    else:
        raw=[x.split() for x in lines if not x.startswith('#')]
        assert all(len(x)==8 for x in raw),'not eight-column TUM'
        schema='TUM timestamp XYZ quaternion XYZW'
        write(out/'reference-schema.json',dict(format=kind,columns=8,schema=schema))
    assert len(raw)>20
    t=np.array([stamp(x[0]) for x in raw],np.int64);v=np.array([x[1:] for x in raw],np.float64)
    assert v.shape==(len(t),7) and np.isfinite(v).all() and np.all(np.diff(t)>0)
    norms=np.linalg.norm(v[:,3:],axis=1);assert np.max(abs(norms-1))<.02
    v[:,3:]/=norms[:,None]
    return t,v,schema
def ref_pose(t,v,ns,origin):
    j=int(np.searchsorted(t,ns))
    if j<len(t) and t[j]==ns:
        p=v[j,:3];R=Rotation.from_quat(v[j,3:]);dt=0
    else:
        if j==0 or j==len(t) or max(ns-t[j-1],t[j]-ns)>150_000_000:return None,None
        a=(ns-t[j-1])/float(t[j]-t[j-1]);p=(1-a)*v[j-1,:3]+a*v[j,:3]
        R=Slerp([0.,1.],Rotation.from_quat(v[j-1:j+1,3:]))([a])[0]
        dt=int(max(ns-t[j-1],t[j]-ns))
    T=np.eye(4);T[:3,:3]=R.as_matrix();T[:3,3]=p-origin
    return T,dt
def pcd(p):
    with p.open('rb') as f:
        h={}
        for _ in range(32):
            a=f.readline().decode('ascii').split()
            if a and not a[0].startswith('#'):h[a[0]]=a[1:]
            if a[:1]==['DATA']:break
        assert h['FIELDS']==['x','y','z'] and h['DATA']==['binary'] and h['TYPE']==['F']*3
        size=int(h['SIZE'][0]);assert size in (4,8) and h['SIZE']==[str(size)]*3
        n=int(h['POINTS'][0]);v=np.frombuffer(f.read(),dtype='<f'+str(size)).reshape(-1,3)
        assert len(v)==n and np.isfinite(v).all()
        return v
def savepcd(p,v):
    n=len(v)
    with p.open('wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode());v.astype('<f4').tofile(f)
class Tiles:
    # Tiles depend on source XYZ and a deterministic grid, never on reference geometry.
    # Only tile selection uses the seed; fixed 40 m grid, 90 m XY halo.
    def __init__(self,p,tmp):
        self.x=pcd(p);self.tmp=tmp;self.last=None;self.model=None;self.stats={};self.negative_test=None
    def get(self,T):
        k=tuple(np.floor(T[:2,3]/40).astype(int).tolist())
        if self.last==k:return self.model
        self.model=None;self.last=k
        c=(np.array(k)+.5)*40;mask=np.all(abs(self.x[:,:2]-c)<=90,axis=1);v=self.x[mask]
        n=len(v);key=str(k)
        if n<100:
            self.stats[key]=dict(points=n,blocked='no_source_coverage');return None
        if n>2_500_000:
            self.stats[key]=dict(points=n,blocked='bounded_memory');return None
        dst=self.tmp/'local-source.pcd';savepcd(dst,v)
        self.model=GuardModels(dst);self.stats[key]=dict(points=n,models=self.model.stats(),crop_sha256=receipt.sha(dst))
        return self.model
def trial(tiles,raw,seed):
    if seed is None:return dict(reason='seed_unavailable',accepted=False),None
    start=time.monotonic();m=tiles.get(seed)
    if m is None:return dict(reason='source_tile_unavailable',accepted=False),None
    # One negative test on first actual tile and actual unchanged query scan.
    if tiles.negative_test is None:
        far=seed.copy();far[:3,3]+=10000
        w,d=solve_guard(m,raw,far);assert w is None
        tiles.negative_test=d['reason']
    s=support(m.base,g.ds(raw),seed);T,d=solve_guard(m,raw,seed)
    a=split(m.model if d['route']=='MS-fallback' else m.base,raw,seed) if T is not None else None
    ok=bool(T is not None and a['passed'])
    q=dict(reason=d['reason'] if T is None else ('split_pass' if ok else 'split_reject'),accepted=ok,seed_support=s,solver=d,independent_split=a,offline_elapsed_s=time.monotonic()-start)
    if ok:q['T_map_raw_sensor_hypothesis']=T.tolist()
    return q,T if ok else None
def stats(rows):
    n=len(rows);yes=sum(r['accepted'] for r in rows)
    return dict(attempted=n,split_pass=yes,rate=yes/n if n else None,reason_counts=dict(collections.Counter(r['reason'] for r in rows)),
        median_seed_support=float(np.median([r['seed_support']['near_fraction'] for r in rows if 'seed_support' in r])) if any('seed_support' in r for r in rows) else None)
def fetch_reference(case,tmp,out):
    lock=read(H/'REFERENCE_LOCK.json')[case];a=lock['reference']
    cfg=tmp/'rclone.conf';cfg.touch(mode=0o600);cfg.write_text(inv.config(os.environ.pop('DRIVE_CONFIG')))
    def r(args):
        z=subprocess.run(['rclone','--config',str(cfg),'--log-level','ERROR','--stats','0','--timeout','90s','--retries','1',*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=180)
        assert z.returncode==0,'rclone reference acquisition failed'
        return z.stdout
    remote=lock['root']+a['path'];m=inv.observed(json.loads(r(['lsjson','--stat','--hash',remote])))
    assert (m['id'],m['size'],m['md5'],m['is_dir'])==(a['id'],a['bytes'],a['md5'],False)
    p=tmp/'pose-reference';r(['copyto',remote,str(p)]);assert p.stat().st_size==a['bytes'] and inv.digest(p,'md5')==a['md5']
    write(out/'reference-receipt.json',dict(source=a,sha256=receipt.sha(p),reference_used_for_seed=True,not_accuracy=True))
    return trajectory(p,lock['format'],out)
def run(case,mapname,queryname,mp,qp,out,lio=None):
    out.mkdir(parents=True,exist_ok=True)
    q=dict(stage='locked_input',case=case,map=mapname,query=queryname,reference_assisted=True,raw_not_deskewed=True,pose_frame_hypothesis='published pose interpreted as T_native_raw_sensor; unverified, no fitted alignment and no frame promotion',formal_accuracy=False,online_runtime=False,emitted_HF_factors=0,promotion=False)
    try:
        L=read(H/'ARTIFACT_LOCK.json')
        for n,p in ((mapname,mp),(queryname,qp)):
            receipt.meta(L[n]);receipt.tree(L[n],p)
        a=read(mp/'report.json');b=read(qp/'report.json')
        assert a['stage']==b['stage']=='completed' and a['source_only_map'] and not a['uses_query_reference_for_map'] and b['native_raw_scan_tape']
        src=mp/a['map']['fine']['path'];assert receipt.sha(src)==a['map']['fine']['sha256']
        origins=a['map'].get('origin_native_m',[0,0,0]);origin=np.array(origins)
        if 'origin_native_m' in a['map']:
            assert receipt.sha(mp/'coordinate-contract.json')==a['map']['coordinate_contract_sha256']
            assert read(mp/'coordinate-contract.json')['origin_native_m']==origins
        roster=read(qp/'query-roster.json');assert len(roster)==b['scans'] and receipt.sha(qp/'query-roster.json')==b['roster_sha256']
        q.update(source_map_sha256=receipt.sha(src),roster_sha256=b['roster_sha256'],origin_native_m=origins,source_frame=b['frame_id'])
        q['stage']='reference_acquisition';write(out/'report.json',q)
        with tempfile.TemporaryDirectory(prefix='map5h-') as tmp:
            tmp=Path(tmp);t,v,schema=fetch_reference(case,tmp,out)
            q.update(reference_schema=schema,reference_count=len(t),reference_span_ns=[int(t[0]),int(t[-1])],reference_native_xyz_min=v[:,:3].min(axis=0).tolist(),reference_native_xyz_max=v[:,:3].max(axis=0).tolist())
            q['stage']='matching';write(out/'report.json',q)
            tiles=Tiles(src,tmp);nom=[];pert=[];causal={'fixed':[],'feedback':[]};anchor=None;Af=None;A=None
            if lio:
                lock=read(H/'LIO_LOCK.json');receipt.meta(lock);receipt.tree(lock,lio)
                assert read(lio/'c6-evidence/qualification.json')['source_lock']['sha256']==b['source_lock']['source']['sha256']
                lt,lv,_=trajectory(lio/'f2a2/C1/lio_local.tum','tum',tmp)
            for i,row in enumerate(roster):
                ns=int(row['header_ns']);p=qp/'scans'/row['file'];assert p.name==row['file'] and receipt.sha(p)==row['pcd_sha256']
                raw=pcd(p);seed,dt=ref_pose(t,v,ns,origin)
                # Nominal and same deterministic, in-gate perturbation (0.20 m, 3 deg).
                r,T=trial(tiles,raw,seed);r.update(index=i,header_ns=ns,reference_bracket_max_ns=dt);nom.append(r)
                P=None
                if seed is not None:
                    P=seed.copy();P[:3,3]+=np.array([.2,0,0]);P[:3,:3]=Rotation.from_euler('z',3,degrees=True).as_matrix()@P[:3,:3]
                s,_=trial(tiles,raw,P);s.update(index=i,header_ns=ns);pert.append(s)
                if lio:
                    j=int(np.searchsorted(lt,ns,side='right')-1)
                    # Past-only LIO samples; frame identity is a diagnostic hypothesis.
                    O=g.pose(lv[j]) if j>=0 and ns-lt[j]<=150_000_000 else None
                    if anchor is None and T is not None and O is not None:
                        anchor=dict(i=i,header_ns=ns,lio_ns=int(lt[j]),T_map_raw_sensor_hypothesis=T.tolist());Af=T@np.linalg.inv(O);A=Af.copy()
                    elif anchor is not None:
                        for mode,X in [('fixed',Af),('feedback',A)]:
                            z,Z=trial(tiles,raw,X@O if O is not None else None);z.update(index=i,header_ns=ns,lio_source_ns=int(lt[j]) if O is not None else None,anchor_ns=anchor['header_ns']);causal[mode].append(z)
                            if mode=='feedback' and Z is not None:A=Z@np.linalg.inv(O)
                if i%20==0:print('processed',i+1,'of',len(roster),'nominal split',sum(x['accepted'] for x in nom),flush=True)
            write(out/'nominal.json',nom);write(out/'perturbed.json',pert)
            summary=dict(nominal=stats(nom),perturbed=stats(pert))
            if lio:
                write(out/'causal-after-oracle-anchor.json',dict(anchor=anchor,arms=causal,identity_sensor_to_lio_pose_frame_unqualified=True,after_anchor_reference_not_used_for_seeds=True))
                summary['causal_after_reference_assisted_anchor']={k:stats(rows) for k,rows in causal.items()}
            q.update(stage='completed',summary=summary,negative_far_seed_test=tiles.negative_test,tiles=tiles.stats,oracle_anchor=anchor,
                full_roster_count=len(roster),reference_seed_associations=sum(r['reference_bracket_max_ns'] is not None for r in nom),
                matcher_policy='unchanged K12-MS-guard and 1m disjoint split',perturbation='map x +0.20m, map yaw +3deg',crop='fixed 40m grid centered XY halo 90m',causal_after_anchor=bool(lio),no_reference_for_causal_seeds_after_anchor=True)
    finally:
        write(out/'report.json',q);print(json.dumps({k:v for k,v in q.items() if k!='tiles'},allow_nan=False),flush=True)
if __name__=='__main__':
    run(*sys.argv[1:4],*map(Path,sys.argv[4:]))
