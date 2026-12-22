"""Build true spatial PCD tiles from independent Seq1 mapping only; seal real query scans and causal GNSS-only seeds separately."""
import argparse,bisect,collections,csv,json,pathlib,shutil,zipfile
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_prepare import get,sha,require,write
from c0c1_prepare import sidecar,ns,enu
from p08_prepare import read,frame,mat,posevec,check_manifest
from c0b3c2_eval import load
HERE=pathlib.Path(__file__).resolve().parent
def spec():return read(HERE/'p09b-request.json')
def key(x,y):return f'{int(x)}_{int(y)}'
def tile_id(p,size):return tuple(map(int,np.floor(np.asarray(p[:2])/size)))
def nearby(center,halo):
    return {(center[0]+x,center[1]+y) for x in range(-halo,halo+1) for y in range(-halo,halo+1)}
def pcd(b):
    head,raw=b.split(b'DATA binary\n',1);h=dict(l.decode().split(maxsplit=1) for l in head.splitlines() if l and not l.startswith(b'#'))
    require(h['FIELDS']=='x y z intensity' and h['SIZE']=='4 4 4 4' and h['TYPE']=='F F F F' and h['COUNT']=='1 1 1 1' and h['HEIGHT']=='1','native PCD XYZI binary format')
    p=np.frombuffer(raw,dtype='<f4').reshape(-1,4);require(len(p)==int(h['POINTS'])==int(h['WIDTH']) and np.isfinite(p).all(),'PCD layout and finiteness');return p
def encode(p):
    n=len(p);return (f'# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode()+np.asarray(p,dtype='<f4').tobytes()
def create_maps(a):
    r=spec();prior=read(HERE/'a2c0c1-request.json')
    # Independent mapping data only. No query poses, GNSS or survey needed to decide retention.
    with zipfile.ZipFile(get(r['map'],a.cache)) as z:
        m=json.loads(z.read('map_manifest.json'));raw=z.read('map.pcd');trajectory=z.read('mapping_imu.tum')
    require(sha(raw)==m['map_sha256'] and sha(trajectory)==m['trajectory_sha256'] and m['source_sequence']=='construction_seq1' and not m['uses_query_data'] and not m['uses_gnss_in_mapping'],'independent immutable map')
    p=pcd(raw);require(len(p)==m['point_count'],'map count');size=r['tile_size_m'];k=np.floor(p[:,:2]/size).astype(int)
    unique,inv=np.unique(k,axis=0,return_inverse=True);groups=[(tuple(map(int,v)),np.flatnonzero(inv==i)) for i,v in enumerate(unique)]
    rt,rv=sidecar(a.official/'data/construction_seq1/rtk.txt',prior['sidecar_seq1'])
    rows=[l.split() for l in trajectory.decode().splitlines()];tt=np.array([ns(x[0]) for x in rows],dtype=np.int64);xyz=np.array([list(map(float,x[1:4])) for x in rows])
    ix=np.clip(np.searchsorted(rt,tt),1,len(rt)-1);ix=np.where(tt-rt[ix-1]<=rt[ix]-tt,ix-1,ix);valid=np.abs(rt[ix]-tt)<=r['mapping_status_max_assoc_ns'];nonfixed=valid&(rv[ix,3]!=4)
    core={tile_id(x,size) for x in xyz[nonfixed]};retained=set().union(*(nearby(c,r['retention_halo_tiles']) for c in core));allkeys={v for v,_ in groups};retained&=allkeys
    require(0<len(retained)<len(allkeys),'spatial retention subset')
    roots={v:a.out/v for v in ('full','tiled','light')}
    for v,d in roots.items():d.mkdir(parents=True,exist_ok=True)
    (roots['full']/'map.pcd').write_bytes(raw);files={}
    counts=0
    for xy,idx in groups:
        b=encode(p[idx]);q=pcd(b);require(np.array_equal(q,p[idx]) and all(tile_id(v,size)==xy for v in q[:,:2]),'lossless disjoint tile')
        f='tile_'+key(*xy)+'.pcd';(roots['tiled']/f).write_bytes(b);files[key(*xy)]=dict(xy=list(xy),file=f,count=len(idx),sha256=sha(b),bytes=len(b))
        if xy in retained:(roots['light']/f).write_bytes(b);counts+=len(idx)
    require(sum(x['count'] for x in files.values())==len(p) and counts==sum(files[key(*xy)]['count'] for xy in retained),'lossless accounting')
    base=dict(map_id=m['map_id'],map_sha256=m['map_sha256'],source_sequence=m['source_sequence'],tile_size_m=size,active_halo_tiles=r['active_halo_tiles'],query_data_used_for_retention=False,promotion=False)
    write(roots['full']/'manifest.json',dict(base,mode='full',files={'map':dict(file='map.pcd',count=len(p),sha256=sha(raw),bytes=len(raw))},point_count=len(p)))
    for mode in ('tiled','light'):
        fs=files if mode=='tiled' else {key(*xy):files[key(*xy)] for xy in sorted(retained)}
        write(roots[mode]/'manifest.json',dict(base,mode=mode,files=fs,point_count=sum(x['count'] for x in fs.values()),retention_core_tile_ids=[key(*xy) for xy in sorted(core)],retention_halo_tiles=r['retention_halo_tiles']))
    return dict(total_points=len(p),full_tiles=len(files),retained_tiles=len(retained),light_points=counts,light_point_fraction=counts/len(p),full_pcd_bytes=len(raw),all_tile_bytes=sum(x['bytes'] for x in files.values()),light_tile_bytes=sum(files[key(*xy)]['bytes'] for xy in retained),mapping_matched=int(valid.sum()),mapping_nonfixed=int(nonfixed.sum()),mapping_core_tiles=len(core),map_sha256=m['map_sha256'],no_query_data=True)
def query(a):
    r=spec();c2=read(HERE/'a2c0b3c2-request.json');base=a.out/'private-base';base.mkdir(exist_ok=True)
    with zipfile.ZipFile(get(r['base'],a.cache)) as z:z.extractall(base)
    check_manifest(base);g=read(base/'gnss-all.json');s=read(base/'sensor/live-receipt.json');init=read(base/'motion-init.json')
    with zipfile.ZipFile(get(r['seed'],a.cache)) as z:
        q=json.loads(z.read('native-qualification.json'));require(q['profile']=='ramp3' and q['native_audit_pass'] and q['map_factors']==0,'map-free native seed')
        p=a.out/'seed.csv';p.write_bytes(z.read('gnss/enu_world.csv'))
    with zipfile.ZipFile(get(r['p09a_result'],a.cache)) as z:qres=json.loads(z.read('qualification.json'))
    require(qres['comparison_qualified'] and q==qres['native']['ramp3'],'qualified native seed identity')
    se=load(p);stamps=list(se);reg=int(init['delivery_ns']);require(stamps[0]==reg,'native motion registration')
    georef=read(HERE/'c0c1-georef-ci-result.json');require(georef['qualified'] and georef['query_truth_read']==False and georef['map_sha256']==c2['map_sha256'],'physical independent map georef')
    o=np.array(georef['origin_lat_lon_ellipsoid_h']);origin=np.array(g['origin']);N=np.eye(4);N[:3,:3]=frame(origin)@frame(o).T;N[:3,3]=enu(o[None,:],origin)[0];T_M_E=np.linalg.inv(N@np.array(georef['T_enu_map']))
    ticks=[int(l.split()[0]) for l in (base/'sensor/imu.txt').read_text().splitlines()];local={int(l.split()[0]):l.split()[1:] for l in (base/'sensor/local.txt').read_text().splitlines()}
    d=a.out/'query';d.mkdir(exist_ok=True);(d/'scans').mkdir(exist_ok=True);jobs=[];skip=0
    with zipfile.ZipFile(get(r['source'],a.cache)) as z:
        m=z.read('source-manifest.json');man=json.loads(m);require(sha(m)==c2['source_manifest_sha256'] and man['source_qualification_pass'],'original full immutable cloud tape')
        packet=z.read('dense/packets.txt');require(sha(packet)==s['packet_manifest_sha256'],'packet tape hash')
        rows=[l.split() for l in packet.decode().splitlines()];require(len(rows)==587 and len(man['cloud_sha256'])==587,'source cloud count')
        for row in rows:
            name,n,*pose=row;n=int(n);require(local[n]==pose,'atomic state and cloud');b=z.read('dense/'+name);h=man['cloud_sha256'][name];require(sha(b)==h,'actual scan hash')
            if n<=reg:skip+=1;continue
            i=bisect.bisect_right(stamps,n)-1;k=bisect.bisect_left(ticks,n+r['query_delivery_delay_ns']);require(i>=0 and k<len(ticks) and 0<=n-stamps[i]<=r['seed_max_age_ns'],'causal source seed')
            ts=ticks[k];P=T_M_E@mat(se[stamps[i]])
            (d/'scans'/name).write_bytes(b)
            jobs.append(dict(source_ns=str(n),release_ns=str(ts),seed_ns=str(stamps[i]),map_seed=posevec(P),scan=name,scan_sha256=h))
    require(len(jobs)+skip==587 and skip>0 and len(jobs)>500,'all scans accounted')
    write(d/'jobs.json',dict(jobs=jobs,startup_skipped=skip,source='actual ramp3 map-free native HF outputs at or before scan source; no prior query map result, no feedback',query_truth_read=False,seed_profile='ramp3'))
    write(d/'fixed-arrivals.json',dict(rows=[{k:e[k] for k in ('source_ns','delivery_ns','status')} for e in g['rows']],source_sha256=g['source_sha256']))
    # No raw future estimated trajectory, map measurement, official reference, or GNSS coordinates in worker input.
    p.unlink();shutil.rmtree(base)
    return dict(scheduled=len(jobs),startup_skipped=skip,seed_max_age_ns=max(int(x['source_ns'])-int(x['seed_ns']) for x in jobs),first_source_ns=jobs[0]['source_ns'],last_source_ns=jobs[-1]['source_ns'],query_truth_read=False)
def main(a):
    a.out.mkdir(parents=True,exist_ok=True);a.cache.mkdir(parents=True,exist_ok=True)
    summary=dict(experiment_id=spec()['experiment_id'],map=create_maps(a),query=query(a),promotion=False)
    write(a.out/'preflight.json',summary);print(json.dumps(summary),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('cache','official','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    main(p.parse_args())
