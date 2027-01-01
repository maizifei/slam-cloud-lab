"""Map-5-J: locked official sequence/map compatibility screen; gated native
query scan probe on a different scene-matched sequence. No fitted alignment,
no formal precision, no map factor input.
"""
import hashlib,json,os,shutil,subprocess,sys,tempfile
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5h'));import seeded_match as m
sys.path.insert(0,str(U/'map5fg'));import query_tape as qt
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores,get_typestore
def run(case,mp,out):
    out.mkdir(parents=True,exist_ok=True)
    q=dict(stage='locked_map',case=case,reference_geometry_screen_only=True,frame_identity_certified=False,formal_accuracy=False,emitted_HF_factors=0,promotion=False)
    try:
        lock=m.read(H/'ASSET_LOCK.json')['map5F-FPV2-'+case+'-source-map'];m.receipt.meta(lock);m.receipt.tree(lock,mp)
        a=m.read(mp/'report.json');fine=mp/a['map']['fine']['path'];coarse=mp/a['map']['coarse']['path']
        assert m.receipt.sha(fine)==a['map']['fine']['sha256'] and m.receipt.sha(coarse)==a['map']['coarse']['sha256']
        xyz=m.pcd(coarse);lo=np.array(a['map']['exact_finite_xyz_min']);hi=np.array(a['map']['exact_finite_xyz_max'])
        tree=cKDTree(xyz);items=m.read(H/'FPV2_METADATA_LOCK.json');sources={Path(x['path']).stem:x for x in items if x['path'].startswith('sensor_data/')}
        with tempfile.TemporaryDirectory(prefix='fpv2-j-',dir='/tmp') as d:
            d=Path(d);cfg=d/'rclone.conf';cfg.touch(mode=0o600);cfg.write_text(m.inv.config(os.environ.pop('DRIVE_CONFIG')))
            def tool(args,timeout):
                p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
                assert p.returncode==0,'tool failed '+Path(args[0]).name
                return p.stdout
            def drive(args,timeout):return tool(['rclone','--config',str(cfg),'--log-level','ERROR','--stats','0','--retries','1','--timeout','90s',*args],timeout)
            def fetch(x,path,timeout=180):
                remote='gdrive:FusionPortableV2_dataset_release/'+x['path']
                z=m.inv.observed(json.loads(drive(['lsjson','--stat','--hash',remote],120)))
                assert (z['id'],z['size'],z['md5'],z['is_dir'])==(x['id'],x['bytes'],x['md5'],False)
                drive(['copyto',remote,str(path)],timeout);assert path.stat().st_size==x['bytes'] and m.inv.digest(path,'md5')==x['md5']
                return dict(source=x,sha256=m.receipt.sha(path))
            tracks={};screen=[];receipts={}
            for x in items:
                if x['path'].startswith('sensor_data/'):continue
                name=Path(x['path']).name;dest=d/name;receipts[name]=fetch(x,dest)
                if name.endswith('.yaml'):
                    shutil.copyfile(dest,out/name);continue
                seq=dest.stem;t,v,schema=m.trajectory(dest,'tum',d);tracks[seq]=(t,v)
                # Entire official trajectory bbox and deterministic uniformly sampled
                # nearest map geometry. Pose origin itself is not a measured surface.
                p=v[:,:3];z=p[np.linspace(0,len(p)-1,min(len(p),2000),dtype=int)]
                dist,_=tree.query(z,workers=2)
                bbox=float(np.mean(np.all((p>=lo-5)&(p<=hi+5),axis=1)))
                near=float(np.mean(dist<=10));eligible=(seq.startswith('ugv_parking') if case=='parking' else seq.startswith('ugv_campus'))
                screen.append(dict(sequence=seq,reference_rows=len(p),trajectory_xyz_min=p.min(axis=0).tolist(),trajectory_xyz_max=p.max(axis=0).tolist(),bbox_margin5m_fraction=bbox,within10m_of_coarse_map_fraction=near,nn_p50_m=float(np.median(dist)),nn_p95_m=float(np.percentile(dist,95)),
                    scene_name_candidate=eligible,raw_archive_bytes=sources.get(seq,{}).get('bytes'),predeclared_geometry_gate=bool(eligible and bbox>=.8 and near>=.8)))
            m.write(out/'metadata-receipts.json',receipts);m.write(out/'coverage.json',screen)
            q.update(stage='coverage_complete',map_sha256=m.receipt.sha(fine),map_bounds=[lo.tolist(),hi.tolist()],coverage=screen,gate='scene-name compatible, >=80% trajectory within bbox +5m and >=80% sampled positions within 10m of map; not registration or surveyed frame certification')
            m.write(out/'report.json',q)
            eligible=[r for r in screen if r['predeclared_geometry_gate'] and 0<(r['raw_archive_bytes'] or 0)<=8_000_000_000]
            if not eligible:
                q.update(stage='completed',native_probe='blocked by coordinate-coverage or archive budget; no matcher failure claim');return
            chosen=min(eligible,key=lambda r:(-r['within10m_of_coarse_map_fraction'],-r['bbox_margin5m_fraction'],r['raw_archive_bytes'],r['sequence']))
            seq=chosen['sequence'];q['selected_sequence']=seq;q['stage']='native_candidate_download';m.write(out/'report.json',q)
            ar=d/'source.7z';x=sources[seq];assert shutil.disk_usage(d).free>x['bytes']+3*1024**3
            q['raw_archive_receipt']=fetch(x,ar,3600)
            listing=tool(['7z','l','-slt','-ba',str(ar)],120).decode(errors='strict')
            entries=[dict(line.split(' = ',1) for line in block.splitlines() if ' = ' in line) for block in listing.strip().split('\n\n')]
            files=[z for z in entries if z.get('Path') and z.get('Folder','-')!='+']
            assert len(files)==1 and files[0]['Path'].lower().endswith('.bag')
            n=files[0]['Path'];path=Path(n);assert not path.is_absolute() and all(k not in ('..','.','') for k in path.parts) and '\\' not in n and not n.startswith('-')
            size=int(files[0]['Size']);assert 0<size<shutil.disk_usage(d).free-2*1024**3
            tool(['7z','x','-y','-spd','-o'+str(d),str(ar),n],1800);bag=d/path
            assert bag.is_file() and not bag.is_symlink() and bag.stat().st_size==size
            q['native_bag']=dict(path=n,bytes=size,sha256=m.receipt.sha(bag));ar.unlink()
            rt,rv=tracks[seq];tiles=m.Tiles(fine,d);rows=[];store=get_typestore(Stores.ROS1_NOETIC)
            with Reader(bag) as r:
                cs=[c for c in r.connections if c.topic=='/os_cloud_node/points']
                assert cs and all(c.msgtype=='sensor_msgs/msg/PointCloud2' for c in cs)
                # Uniform record-time grid; independent of match or reference score.
                first=None;period=max(1,int((r.end_time-r.start_time)/20));prev=-1;count=0
                for c,t,raw in r.messages(connections=cs):
                    count+=1
                    if first is None:first=t
                    k=(t-first)//period
                    if k<=prev:continue
                    prev=k
                    p=store.deserialize_ros1(raw,c.msgtype);z,_=qt.xyz(p)
                    h=int(p.header.stamp.sec)*10**9+int(p.header.stamp.nanosec)
                    seed,dt=m.ref_pose(rt,rv,h,np.zeros(3))
                    ans,_=m.trial(tiles,z,seed);ans.update(record_ns=int(t),header_ns=h,reference_bracket_max_ns=dt,frame=p.header.frame_id,raw_sha256=hashlib.sha256(raw).hexdigest())
                    rows.append(ans);print('probe',len(rows),ans['reason'],flush=True)
            m.write(out/'native-probe-rows.json',rows)
            q.update(stage='completed',native_probe='actual raw scan geometry, reference-assisted frame hypothesis only',original_scan_count=count,summary=m.stats(rows),negative_test=tiles.negative_test)
    finally:
        m.write(out/'report.json',q);print(json.dumps(q,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
