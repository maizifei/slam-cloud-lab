"""Separate actual cloud/time inventory from B1's precomputed seeds. No truth or historical map result in native fixtures."""
import argparse,bisect,json,pathlib,shutil,zipfile
import numpy as np
from c0b3c2_prepare import get,sha,require,write
from p08_prepare import read,check_manifest,frame,posevec
from c0c1_prepare import enu
from p09b_runtime import manifest
HERE=pathlib.Path(__file__).resolve().parent
def spec():return read(HERE/'p09b2-request.json')
def prepare(cache,out):
    r=spec();out.mkdir(parents=True,exist_ok=True);cache.mkdir(parents=True,exist_ok=True)
    for k in ('base','query','full','light','tiled'):
        dest=out/('frozen-query' if k=='query' else k);dest.mkdir(exist_ok=True)
        with zipfile.ZipFile(get(r[k],cache)) as z:z.extractall(dest)
    with zipfile.ZipFile(get(r['paired'],cache)) as z:q=json.loads(z.read('qualification.json'))
    require(q==read(HERE/'p09b1-paired-result.json') and q['comparison_qualified'] and all(v for k,v in q['diagnostic_screens'].items() if k!='criteria'),'B1 diagnostic gate')
    b=out/'base';require(check_manifest(b)['no_map'],'map-free graph base')
    g=read(b/'gnss-all.json');init=read(b/'motion-init.json');reg=int(init['delivery_ns']);s=read(b/'sensor/live-receipt.json')
    f=out/'frozen-query';jobs=read(f/'jobs.json');fixes=read(f/'fixed-arrivals.json')
    require(not jobs['query_truth_read'] and fixes['rows']==[{k:e[k] for k in ('source_ns','delivery_ns','status')} for e in g['rows']],'actual fixed arrivals')
    # Exact WGS84 map-to-receiver ENU transform, independently mapped Seq1.
    geo=read(HERE/'c0c1-georef-ci-result.json');require(geo['qualified'] and not geo['query_truth_read'] and geo['map_sha256']==q['physical_map']['map_sha256'],'independent georef')
    o=np.array(geo['origin_lat_lon_ellipsoid_h']);origin=np.array(g['origin']);N=np.eye(4);N[:3,:3]=frame(origin)@frame(o).T;N[:3,3]=enu(o[None,:],origin)[0];T=N@np.array(geo['T_enu_map'])
    mapmeta=dict(enu_map=posevec(T),map_id=geo['map_id'],map_sha256=geo['map_sha256'],query_truth_read=False)
    for k in ('full','light','tiled'):
        m=manifest(out/k,k);require(m['map_sha256']==geo['map_sha256'] and m['map_id']==geo['map_id'],'map georef ID')
        write(out/k/'georef.json',mapmeta)
    d=out/'query';d.mkdir(exist_ok=True);(d/'scans').mkdir(exist_ok=True)
    ticks=[int(l.split()[0]) for l in (b/'sensor/imu.txt').read_text().splitlines()];local={int(l.split()[0]) for l in (b/'sensor/local.txt').read_text().splitlines()}
    rows=[]
    for e in jobs['jobs']:
        n=int(e['source_ns']);rel=int(e['release_ns']);require(n>reg and n in local and rel==ticks[bisect.bisect_left(ticks,n+50_000_000)],'source and release identity')
        p=f/'scans'/e['scan'];require(sha(p.read_bytes())==e['scan_sha256'],'actual cloud hash')
        shutil.copyfile(p,d/'scans'/p.name)
        rows.append({k:e[k] for k in ('source_ns','release_ns','scan','scan_sha256')})
    require(len(rows)==q['modes']['full']['source_count']==566 and len({e['source_ns'] for e in rows})==566,'common source')
    write(d/'jobs.json',dict(jobs=rows,query_truth_read=False,precomputed_seeds_included=False,source='B1 immutable actual scans and release timestamps; pose removed'))
    write(d/'georef.json',mapmeta)
    require(len(list((d/'scans').glob('*.pcd')))==566,'physical scan inventory')
    write(out/'preflight.json',dict(experiment_id=r['experiment_id'],clouds=len(rows),map_identity=mapmeta,base_manifest=check_manifest(b),precomputed_seeds_in_native_fixture=False,b1_gates_pass=True,promotion=False))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('cache','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();prepare(a.cache,a.out)
