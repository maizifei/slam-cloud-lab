"""Immutable real sensor tape, source-timestamp-only perturbations, evaluator isolated."""
import argparse, pathlib, json, shutil, sys, zipfile
import numpy as np
HERE=pathlib.Path(__file__).resolve().parent
MAP=HERE.parents[1]/'map';sys.path.insert(0,str(MAP))
from p08_prepare import sensor,check_manifest,manifest,read,write,request,first_alignment,require
from c0b3c2_prepare import get
from c0c1_prepare import enu
from p09b_runtime import manifest as map_manifest
REQ=read(HERE/'request.json')
def extract(spec,cache,dest):
    dest.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(get(spec,cache)) as z:z.extractall(dest)
def derive(base,out,mode):
    original=check_manifest(base);s,local,imus=sensor(base);ticks=[n for n,_ in imus]
    start=int(s['origin_ns']);gn=read(base/'gnss-all.json');old=read(base/'motion-init.json')
    if mode=='late':
        cutoff=start+REQ['late_start_s']*10**9;keep=lambda n:n>=cutoff
    elif mode=='drop':
        lo,hi=[start+t*10**9 for t in REQ['controlled_dropout_s']];keep=lambda n:not lo<=n<hi
    else:raise ValueError(mode)
    rows=[r.copy() for r in gn['rows'] if keep(int(r['source_ns']))]
    removed=[r['source_ns'] for r in gn['rows'] if not keep(int(r['source_ns']))]
    require(len(removed)>100 and len(rows)>100,'actual withheld samples')
    if mode=='late':
        # Origin must not be learned from withheld GNSS observations.
        gn['origin']=rows[0]['lat_lon_h']
        xyz=enu(np.array([x['lat_lon_h'] for x in rows]),gn['origin'])
        for r,p in zip(rows,xyz):r['position_m']=p.tolist()
    gn['rows']=rows;gn['counts']=dict(gn['counts'],available=len(rows),controlled_withheld=len(removed))
    init=first_alignment(local,rows,ticks,int(s['bootstrap_ns']),request()['motion_init'],np.array(read(MAP/'a2c0c1-request.json')['antenna_in_imu_m']))
    reg=int(init['delivery_ns']);init.update(post_registration_factor_count=sum(int(x['source_ns'])>reg for x in rows),withheld_startup_or_inflight=sum(int(x['source_ns'])<=reg for x in rows))
    if mode=='late': require(reg>int(old['delivery_ns']) and int(rows[0]['source_ns'])>=cutoff,'late registration')
    else:
        require(all(init[k]==old[k] for k in ('delivery_ns','last_source_ns','last_lio_source_ns','pairs','train_pairs','holdout_pairs')) and np.allclose(init['enu_hf'],old['enu_hf'],atol=1e-10,rtol=0),'unchanged pre-drop alignment')
    out.mkdir(parents=True,exist_ok=True);shutil.copytree(base/'sensor',out/'sensor')
    write(out/'gnss-all.json',gn);write(out/'motion-init.json',init)
    write(out/'manifest.json',dict(files=manifest(out),query_truth_read=False,no_map=True,promotion=False))
    require(all(check_manifest(out)['files'][k]==v for k,v in original['files'].items() if k.startswith('sensor/')),'identical raw sensors')
    q=dict(mode=mode,original_manifest=original,removed_count=len(removed),first_removed_ns=removed[0],last_removed_ns=removed[-1],registered_ns=init['delivery_ns'],first_retained_source_ns=rows[0]['source_ns'],post_registration_count=init['post_registration_factor_count'],origin_recomputed_from_first_retained=mode=='late',source_sha256=gn['source_sha256'],no_reference=True)
    if mode=='drop':
        q.update(drop_start_ns=str(lo),drop_end_ns=str(hi),first_recovery_source_ns=next(x['source_ns'] for x in rows if int(x['source_ns'])>=hi))
    return q
def run(cache,out,base_only=False):
    cache.mkdir(parents=True,exist_ok=True);out.mkdir(parents=True,exist_ok=True)
    extract(REQ['base'],cache,out/'base')
    q={k:derive(out/'base',out/k,k) for k in ('late','drop')}
    bare=out/'local';bare.mkdir();shutil.copytree(out/'base/sensor',bare/'sensor')
    write(bare/'manifest.json',dict(files=manifest(bare),query_truth_read=False,no_map=True,promotion=False))
    require(all(k.startswith('sensor/') for k in check_manifest(bare)['files']),'no GNSS inputs in local fixture')
    if not base_only:
        extract(REQ['query'],cache,out/'query');extract(REQ['light'],cache,out/'light')
        m=map_manifest(out/'light','light');j=read(out/'query/jobs.json')
        require(not j['query_truth_read'] and not j['precomputed_seeds_included'] and len(j['jobs'])==566,'source-only scan fixture')
        from c0b3c2_prepare import sha
        for x in j['jobs']:require(sha((out/'query/scans'/x['scan']).read_bytes())==x['scan_sha256'],'scan hash')
        require(m['map_sha256']==read(out/'query/georef.json')['map_sha256'] and read(out/'light/georef.json')==read(out/'query/georef.json'),'map identity')
    write(out/'receipt.json',q);print(json.dumps(q,indent=2),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--cache',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--base-only',action='store_true');a=p.parse_args();run(a.cache,a.out,a.base_only)
