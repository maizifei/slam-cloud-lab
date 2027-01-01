"""Source-only deterministic geometry assets, plus separate no-fit overlap audit.
Point reps are original vertices, not synthetic voxel centers. No pose/GT read.
"""
import json,math,os,shutil,subprocess,sys,tempfile
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5d'));import mag_inventory as inv
sys.path.insert(0,str(U/'p3ar1'));import receipt
ROOT={'FPV2':'gdrive:FusionPortableV2_dataset_release/','MAG4D':'gdrive:IROS26_Mag4D/'}
MAG={'campus':('maps/campus_day_fwd_04.ply','maps/campus_day_fwd_01.ply'),'circle':('maps/circle_day_fwd_rev_10.ply','maps/circle_day_fwd_rev_06.ply')}
FP={'campus':'hkustgz_campus_008.pcd','north':'hkustgz_campus_north_building_008.pcd','parking':'underground_parking_merge_0004.pcd'}
VOX=.25;COARSE=.5
def read(p):return json.loads(p.read_text())
def write(p,v):receipt.write(p,v)
def dtype_for(p,h):
    points=h['declared_points'];head=h['header'];kind=p.suffix.lower()
    assert h['valid'] and points>0
    fields=[];offsets=[];formats=[];stride=0
    def add(name,size,fmt,count):
        nonlocal stride
        if name in ('x','y','z'):
            assert count==1 and name not in fields
            fields.append(name);offsets.append(stride);formats.append(fmt)
        stride+=size*count
    if kind=='.pcd':
        tags={x.split()[0].upper():x.split()[1:] for x in head if x and not x.startswith('#')}
        assert tags['DATA']==['binary'],'compact builder requires uncompressed binary PCD'
        names=tags['FIELDS'];sizes=list(map(int,tags['SIZE']));types=tags['TYPE'];counts=list(map(int,tags.get('COUNT',['1']*len(names))))
        assert len(names)==len(sizes)==len(types)==len(counts)
        kindmap={'F':'f','I':'i','U':'u'}
        for n,s,t,c in zip(names,sizes,types,counts):add(n,s,'<'+kindmap[t]+str(s),c)
    elif kind=='.ply':
        fmt=next(x for x in head if x.startswith('format '));assert fmt in ('format binary_little_endian 1.0','format binary_big_endian 1.0')
        endian='<' if 'little' in fmt else '>'
        table={'char':'i1','uchar':'u1','int8':'i1','uint8':'u1','short':'i2','ushort':'u2','int16':'i2','uint16':'u2','int':'i4','uint':'u4','int32':'i4','uint32':'u4','float':'f4','float32':'f4','double':'f8','float64':'f8'}
        vertex=False;first=next(x for x in head if x.startswith('element '));assert first.startswith('element vertex ')
        for x in head:
            if x.startswith('element '):vertex=x.startswith('element vertex ')
            if vertex and x.startswith('property '):
                v=x.split();assert len(v)==3 and v[1] in table
                dt=table[v[1]];add(v[2],int(dt[-1]),endian+dt,1)
    else:raise ValueError(kind)
    assert set(fields)=={'x','y','z'} and 0<stride<=16384
    with p.open('rb') as f:
        for _ in head:f.readline(8192)
        start=f.tell()
    end=start+points*stride
    assert end<=p.stat().st_size
    if kind=='.pcd' and end!=p.stat().st_size:
        # PCL mmap writers can leave up to one page of zero padding.
        trailing=p.stat().st_size-end;assert 0<trailing<=4096,'unexpected binary PCD trailing size'
        with p.open('rb') as f:
            f.seek(end);assert not any(f.read()),'unexpected nonzero trailing PCD bytes'
    return np.dtype(dict(names=fields,formats=formats,offsets=offsets,itemsize=stride)),start,points
def key(x,voxel):
    u=np.floor(x/voxel).astype(np.int64)
    assert np.all(u>=-1048576) and np.all(u<1048576),'coordinate range outside conservative voxel key'
    v=(u+1048576).astype(np.uint64)
    return (v[:,0]<<np.uint64(42))|(v[:,1]<<np.uint64(21))|v[:,2]
def reduce_map(p,voxel=VOX,origin=None):
    h=inv.header(p);dt,start,n=dtype_for(p,h)
    allk=np.empty(0,np.uint64);allv=np.empty((0,3),np.float64);finite=0
    lo=np.full(3,np.inf);hi=np.full(3,-np.inf)
    local_lo=lo.copy();local_hi=hi.copy()
    if origin is not None:origin=np.asarray(origin,dtype=np.float64)
    with p.open('rb') as f:
        f.seek(start)
        for begin in range(0,n,2_000_000):
            z=np.fromfile(f,dtype=dt,count=min(n-begin,2_000_000));assert len(z)==min(n-begin,2_000_000)
            v=np.column_stack([z[a] for a in 'xyz']).astype(np.float64,copy=False);v=v[np.isfinite(v).all(axis=1)]
            finite+=len(v)
            if not len(v):continue
            lo=np.minimum(lo,v.min(axis=0));hi=np.maximum(hi,v.max(axis=0))
            if origin is None:origin=np.floor(v[0]/100.0)*100.0
            v=v-origin
            local_lo=np.minimum(local_lo,v.min(axis=0));local_hi=np.maximum(local_hi,v.max(axis=0));k=key(v,voxel)
            uk,ix=np.unique(k,return_index=True)
            # All preceding chunks take priority over later chunks for stable first-vertex selection.
            vk=np.concatenate((allk,uk));vv=np.concatenate((allv,v[ix]))
            allk,ix=np.unique(vk,return_index=True);allv=vv[ix]
            assert len(allk)<=12_000_000,'voxel memory budget exceeded'
    assert finite>0 and len(allv)>0 and np.all(key(allv,voxel)==allk)
    return allv,dict(input_points=n,finite_points=finite,excluded_nonfinite=n-finite,exact_finite_xyz_min=lo.tolist(),exact_finite_xyz_max=hi.tolist(),local_xyz_min=local_lo.tolist(),local_xyz_max=local_hi.tolist(),origin_native_m=origin.tolist(),voxel_size_m=voxel,points=len(allv),policy='first original finite point in each voxel; sorted integer voxel key')
def save_pcd(path,v):
    vf=v.astype('<f4');err=float(np.max(np.abs(v-vf.astype(np.float64))))
    if err>.005:vf=v.astype('<f8')
    sz=vf.dtype.itemsize;n=len(vf)
    with path.open('wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE {sz} {sz} {sz}\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode());vf.tofile(f)
    return dict(path=path.name,bytes=path.stat().st_size,sha256=receipt.sha(path),points=n,pcd_scalar_bytes=sz,float32_max_cast_error_m=err)
def tile_stats(v,size=40.):
    keys=np.floor(v[:,:2]/size).astype(np.int64);u,c=np.unique(keys,axis=0,return_counts=True)
    return dict(tile_size_m=size,tile_count=len(u),tiles=[dict(ix=int(a),iy=int(b),points=int(x)) for (a,b),x in zip(u,c)])
def compact(p,out):
    v,stats=reduce_map(p);fine=save_pcd(out/'source_map_025m.pcd',v)
    _,ix=np.unique(key(v,COARSE),return_index=True);coarse=save_pcd(out/'source_map_050m.pcd',v[ix])
    write(out/'tile-index.json',tile_stats(v))
    transform=np.eye(4);transform[:3,3]=stats['origin_native_m']
    contract=dict(frame='source_map_local',native_frame='unqualified source-native Cartesian coordinates',units='native units interpreted as metres for diagnostic only',origin_native_m=stats['origin_native_m'],T_native_local=transform.tolist(),T_local_native=np.linalg.inv(transform).tolist(),policy='subtract deterministic 100-unit rounded-down first finite source vertex; no rotation or fit',native_bounds=[stats['exact_finite_xyz_min'],stats['exact_finite_xyz_max']],local_bounds=[stats['local_xyz_min'],stats['local_xyz_max']],georeference_proven=False)
    write(out/'coordinate-contract.json',contract)
    stats['coordinate_contract_sha256']=receipt.sha(out/'coordinate-contract.json')
    stats.update(fine=fine,coarse=coarse,coarse_policy='derived from fine source-only representatives, first by sorted fine key')
    return v,stats
def main(dataset,case,prior,out):
    assert dataset=='MAG4D'
    out.mkdir(parents=True,exist_ok=True)
    name=f'map5E-FPV2-{case}-official-map' if dataset=='FPV2' else 'map5BR2-MAG4D-source-inventory'
    lock=receipt.read(U/'map5d_r1'/'ARTIFACT_LOCK.json')[name];meta=receipt.meta(lock);receipt.tree(lock,prior)
    r=read(prior/'report.json')
    q=dict(stage='locked_input',dataset=dataset,case=case,input_lock=meta,source_only_map=True,uses_query_reference_for_map=False,formal_accuracy=False,georeference_proven=False,independent_traversal_proven=False,promotion=False)
    try:
      with tempfile.TemporaryDirectory(prefix='compactmap-') as tmp:
        tmp=Path(tmp);conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(inv.config(os.environ.pop('DRIVE_CONFIG')))
        def run(args,timeout):
            p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
            if p.returncode:raise RuntimeError(Path(args[0]).name+' operation failed exit='+str(p.returncode))
            return p.stdout
        def drive(args,timeout):return run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--timeout','90s',*args],timeout)
        def fetch(x,dst,expected_sha=None):
            s=inv.observed(json.loads(drive(['lsjson','--stat','--hash',ROOT[dataset]+x['path']],120)))
            assert s['size']==x['bytes'] and s['md5']==x['md5'] and s['id']==x['id'] and s['is_dir'] is False
            assert shutil.disk_usage(tmp).free>x['bytes']+2*1024**3
            drive(['copyto',ROOT[dataset]+x['path'],str(dst)],1800)
            assert dst.stat().st_size==x['bytes'] and inv.digest(dst,'md5')==x['md5']
            sha=receipt.sha(dst)
            if expected_sha:assert sha==expected_sha,'source SHA changed'
            return dict(x,sha256=sha)
        if dataset=='FPV2':
            assert r['archive_payload_verified'] and r['geometry_payload_header_qualified']
            archive=tmp/'source.7z';q['stage']='verified_archive_download';q['source_archive']=fetch(r['source_archive'],archive,r['archive_sha256'])
            rows=[x for x in r['geometry_checks'] if x['path']==FP[case]]
            assert len(rows)==1;row=rows[0]
            dest=tmp/'extracted';dest.mkdir()
            assert shutil.disk_usage(tmp).free>row['bytes']+2*1024**3
            run(['7z','x','-y','-spd','-o'+str(dest),str(archive),row['path']],1200)
            p=dest/row['path'];assert p.is_file() and not p.is_symlink() and p.stat().st_size==row['bytes'] and receipt.sha(p)==row['sha256']
            q['source_geometry']=dict(path=row['path'],sha256=row['sha256'],bytes=row['bytes'])
        else:
            assert r['source_verified'] and r['inventory_complete'];src,tgt=MAG[case]
            candidates=read(prior/'map-candidates.json');allpaths=read(prior/'source-inventory.json')
            def get(p):
                xs=[x for x in candidates if x['path']==p];assert len(xs)==1 and sum(x['path']==p for x in allpaths)==1;return xs[0]
            source=get(src);target=get(tgt);p=tmp/'src.ply'
            prev={'campus':'494154d0d6b8468ffe3a43efb97af2d403f1a2de3b6765d9756f5f8462835d2d','circle':'7f13edbcffd6858cdb65d2cf07d962147e71c0a818444c33c0081ee595c057e4'}[case]
            q['stage']='verified_source_map_download';q['source_geometry']=fetch(source,p,prev)
        q['stage']='source_compaction';write(out/'report.json',q)
        v,stats=compact(p,out);q['map']=stats;q['stage']='source_compaction_finished';write(out/'report.json',q)
        if dataset=='MAG4D':
            # Query session map is separate offline audit ONLY: not part of source map
            # generation or runtime seed. No ICP, no coordinate fit. Not an accuracy result.
            p2=tmp/'offline_audit_query_map.ply';q['offline_query_geometry']=fetch(target,p2)
            y,ys=reduce_map(p2,COARSE,stats['origin_native_m']);_,ix=np.unique(key(v,COARSE),return_index=True);x=v[ix]
            def directed(a,b):
                n=min(len(a),100000);i=np.linspace(0,len(a)-1,n,dtype=np.int64);d,_=cKDTree(b).query(a[i],workers=2)
                return dict(samples=n,nearest_distance_p50_m=float(np.median(d)),nearest_distance_p95_m=float(np.percentile(d,95)),below_025m=float(np.mean(d<=.25)),below_05m=float(np.mean(d<=.5)),below_10m=float(np.mean(d<=1.0)))
            q['offline_geometry_consistency']=dict(query_to_source=directed(y,x),source_to_query=directed(x,y),query_voxel_points=len(y),source_voxel_points=len(x),coordinate_transform='common source-only origin subtraction, equivalent to native identity; no registration or alignment fit',query_geometry_excluded_from_source_map=True,not_scan_overlap_or_accuracy=True,reference_trajectory_read=False)
            q['offline_query_geometry_stats']=ys
        q.update(stage='completed',source_geometry_full_payload_verified=True)
    finally:
        write(out/'report.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
