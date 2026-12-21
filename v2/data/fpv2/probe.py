"""FPV2-only qualification probe. Does not register an executable dataset or change data contracts."""
import argparse,base64,configparser,hashlib,json,os,pathlib,re,shutil,subprocess,tempfile,time
P=pathlib.Path
class ProbeFailure(Exception):pass
def need(ok,msg):
    if not ok:raise ProbeFailure(msg)
def write(p,x):
    p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2,sort_keys=True,allow_nan=False)+'\n')
def digest(p,kind):
    with p.open('rb') as f:return hashlib.file_digest(f,kind).hexdigest()
def validate_req(r):
    base={'experiment_id','provider','remote','dataset_directory','scoped_root_fingerprint','max_sensor_bytes','max_small_bytes'}
    locked=r.get('experiment_id') in ('V2-P1-06-C1-R3','V2-P1-06-C1-R3-R')
    need(set(r)==(base|{'layout','sensor_lock','reference_lock'} if locked else base),'request schema')
    need(r['experiment_id'] in ('V2-P1-06-C1','V2-P1-06-C1-R','V2-P1-06-C1-R2','V2-P1-06-C1-R3','V2-P1-06-C1-R3-R') and r['provider']=='gdrive-rclone' and r['remote']=='gdrive' and r['dataset_directory']=='FusionPortableV2_dataset_release','unexpected source')
    need(re.fullmatch('[0-9a-f]{64}',r['scoped_root_fingerprint']) and 0<r['max_sensor_bytes']<=9*1024**3 and 0<r['max_small_bytes']<=64*1024**2,'budget or scope')
    if locked:
        need(r['layout']=='fpv2_release_groundtruth_sensor_v1','unexpected locked layout')
        for key,prefix,suffix,budget in [('sensor_lock','sensor_data/','.7z','max_sensor_bytes'),('reference_lock','groundtruth/traj/','.txt','max_small_bytes')]:
            lock=r[key]
            need(isinstance(lock,dict) and set(lock)=={'path','bytes','md5'},'lock schema')
            m=re.fullmatch(re.escape(prefix)+r'([A-Za-z0-9_-]+)'+re.escape(suffix),safe_path(lock['path']))
            need(bool(m) and type(lock['bytes']) is int and 0<lock['bytes']<=r[budget] and isinstance(lock['md5'],str) and re.fullmatch('[0-9a-f]{32}',lock['md5']),'invalid lock')
        need(P(r['sensor_lock']['path']).stem==P(r['reference_lock']['path']).stem,'sequence lock mismatch')
def parse_config(raw,remote):
    need(bool(raw.strip()),'expected GOOGLEDRIVE_RCLONE_CONFIG Secret not present')
    candidates=[raw]
    try:candidates.append(base64.b64decode(raw,validate=True).decode())
    except (ValueError,UnicodeError):pass
    for t in candidates:
        cfg=configparser.ConfigParser(interpolation=None)
        try:cfg.read_string(t)
        except configparser.Error:continue
        if cfg.has_section(remote) and cfg.get(remote,'type',fallback='')=='drive':return t,cfg.get(remote,'root_folder_id',fallback='').strip()
    raise ProbeFailure('Secret not a plain or base64 rclone config with expected Google Drive remote')
def safe_path(p):
    if not isinstance(p,str) or not p or p.startswith('/') or '\\' in p or any(x in ('','.', '..') for x in p.split('/')) or any(ord(c)<32 for c in p):raise ProbeFailure('unsafe relative dataset path')
    return p
def run(args,timeout):
    try:r=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout,check=False)
    except subprocess.TimeoutExpired:raise ProbeFailure('bounded command timeout') from None
    if r.returncode:
        # Do not emit raw stderr/URLs/config. These categories are sufficient to plan retry.
        e=r.stderr.decode(errors='replace').lower()
        reason='quota' if any(x in e for x in ('quota','ratelimit','rate limit','downloadquotaexceeded')) else 'not_found' if any(x in e for x in ('not found','directory not found','object not found')) else 'auth_or_permission' if any(x in e for x in ('permission','unauthorized','oauth','invalid_grant','403','401')) else 'command_failed'
        raise ProbeFailure(f'{args[0]} {reason} exit={r.returncode}')
    return r.stdout
def inventory(rows):
    items=[]
    for a in rows:
        p=safe_path(a['Path']);d=bool(a['IsDir'])
        hashes=a.get('Hashes') or {}
        md5=hashes.get('MD5') or hashes.get('md5')
        if md5 is not None:need(re.fullmatch('[0-9a-fA-F]{32}',md5),'remote MD5 syntax')
        items.append(dict(path=p,directory=d,bytes=int(a['Size']),md5=md5.lower() if md5 else None,modified=a.get('ModTime')))
    need(len({x['path'] for x in items})==len(items),'duplicate relative path')
    return items
def choose(items,r):
    # The authorized release has its own traj and map subdirectories.
    need(any(x['path'].lower()=='traj' or x['path'].lower().startswith('traj/') for x in items) and any(x['path'].lower()=='map' or x['path'].lower().startswith('map/') for x in items),'release structure not verified')
    files=[x for x in items if not x['directory'] and x['bytes']>0]
    ref=[x for x in files if x['path'].lower().startswith('traj/') and x['bytes']<=r['max_small_bytes']]
    sensors=[x for x in files if x['path'].split('/')[0].lower() not in ('traj','map') and x['path'].lower().endswith(('.7z','.zip','.tar','.tar.gz','.tgz')) and x['bytes']<=r['max_sensor_bytes']]
    need(bool(ref),'no usable small reference file within budget')
    need(bool(sensors),'no full sensor archive within budget')
    return min(ref,key=lambda x:(x['bytes'],x['path'])),min(sensors,key=lambda x:(x['bytes'],x['path']))
def choose_locked(items,r):
    # FPV2 release inventory at the authorized root: raw sensor archives and
    # ground truth are sibling trees. The immutable request pins a matched pair.
    for prefix in ('sensor_data','groundtruth/traj','groundtruth/map'):
        need(any((x['directory'] and x['path']==prefix) or x['path'].startswith(prefix+'/') for x in items),'locked release structure not verified')
    chosen=[]
    for lock in (r['reference_lock'],r['sensor_lock']):
        matched=[x for x in items if x['path']==lock['path'] and not x['directory']]
        need(len(matched)==1,'locked file absent or ambiguous')
        item=matched[0]
        need(item['bytes']==lock['bytes'] and item['md5']==lock['md5'],'locked inventory size or MD5 mismatch')
        chosen.append(item)
    return tuple(chosen)
def release_view(items):
    # Recognize one parent of actual traj/ and map/ trees inside the already
    # authorized listing. This handles an extra release wrapper without searching Drive.
    by_parent={}
    for x in items:
        parts=x['path'].split('/')
        # Only path components that represent directories, not just filenames.
        for i,part in enumerate(parts if x['directory'] else parts[:-1]):
            if part.lower() in ('traj','map'):
                by_parent.setdefault('/'.join(parts[:i]),set()).add(part.lower())
    parents=[p for p,k in by_parent.items() if k=={'traj','map'}]
    need(len(parents)==1,'release structure not verified or ambiguous')
    parent=parents[0]
    relative=[dict(x,path=x['path'][len(parent)+1:] if parent else x['path'],source_path=x['path']) for x in items if not parent or x['path'].startswith(parent+'/')]
    return parent,relative
def probe(r,out):
    audit=dict(experiment_id=r['experiment_id'],provider=r['provider'],auth_pass=False,inventory_pass=False,small_file_pass=False,full_archive_pass=False,promotion=False,selected=[])
    raw=os.environ.pop('FPV2_RCLONE_CONFIG','')
    try:
        cfg,root=parse_config(raw,r['remote']);del raw
        with tempfile.TemporaryDirectory(prefix='fpv2-private-') as td:
            tmp=P(td);path=tmp/'rclone.conf';path.touch(mode=0o600);path.write_text(cfg);del cfg
            root_match=hashlib.sha256(root.encode()).hexdigest()==r['scoped_root_fingerprint']
            def call(cmd,remote,*other,timeout=180):
                return run(['rclone','--config',str(path),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','3','--contimeout','15s','--timeout','90s',cmd,remote,*map(str,other)],timeout)
            # Never enumerate a personal Drive root unless its configured scope is the previously supplied FPV2 folder.
            prefix=r['remote']+':'+r['dataset_directory']
            try:rows=json.loads(call('lsjson',prefix,'--recursive','--hash','--max-depth','5'))
            except ProbeFailure as e:
                if not (root_match and 'not_found' in str(e)):raise
                prefix=r['remote']+':';rows=json.loads(call('lsjson',prefix,'--recursive','--hash','--max-depth','5'))
            audit['auth_pass']=True
            audit['scoped_root_fingerprint_matches']=root_match
            listings=[]
            # Persist the bounded listing even when its qualification fails. Never expose
            # remote IDs, config, URLs or paths outside the authorized dataset folder.
            def inspect(rows,kind):
                items=inventory(rows)
                listings.append(dict(scope=kind,items=items,entry_count=len(items)))
                write(out/'inventory.json',dict(experiment_id=r['experiment_id'],logical_root=r['dataset_directory'],listings=listings))
                return ('',items) if r.get('layout')=='fpv2_release_groundtruth_sensor_v1' else release_view(items)
            scope='configured_root' if prefix.endswith(':') else 'named_release'
            try:parent,items=inspect(rows,scope)
            except ProbeFailure as e:
                if not (root_match and scope=='named_release' and 'release structure' in str(e)):raise
                # Only the exact user-authorized root may be inspected as an alternative.
                prefix=r['remote']+':';rows=json.loads(call('lsjson',prefix,'--recursive','--hash','--max-depth','5'))
                scope='configured_root';parent,items=inspect(rows,scope)
            audit['listing_scope']=scope;audit['release_wrapper']=parent
            small,sensor=choose_locked(items,r) if r.get('layout')=='fpv2_release_groundtruth_sensor_v1' else choose(items,r)
            audit['inventory_pass']=True
            for kind,item,dst in [('small_reference',small,tmp/'reference'),('sensor_archive',sensor,tmp/('sensor'+''.join(P(sensor['path']).suffixes[-2:])))]:
                need(shutil.disk_usage(tmp).free>=item['bytes']+1024**3,'insufficient scratch disk')
                remote=prefix+('' if prefix.endswith(':') else '/')+item.get('source_path',item['path'])
                t=time.monotonic();call('copyto',remote,dst,timeout=3000)
                need(dst.stat().st_size==item['bytes'],'remote/local size mismatch')
                md5=digest(dst,'md5');need(not item['md5'] or md5==item['md5'],'remote/local MD5 mismatch')
                entry=dict(kind=kind,path=item['path'],source_path=item.get('source_path',item['path']),bytes=dst.stat().st_size,sha256=digest(dst,'sha256'),md5=md5,remote_md5=item['md5'],elapsed_s=round(time.monotonic()-t,3))
                audit['selected'].append(entry)
                if kind=='small_reference':audit['small_file_pass']=True
                else:
                    # 7z tests archived member integrity without extracting or publishing raw content.
                    run(['7z','t','-bd','-bso0','-bsp0',str(dst)],1200)
                    entry['archive_test']='7z t passed';audit['full_archive_pass']=True
                write(out/'source-receipt.json',audit)
    except (ProbeFailure,OSError,ValueError,KeyError,TypeError,json.JSONDecodeError) as e:
        audit['failure']=str(e) if isinstance(e,ProbeFailure) else type(e).__name__
    finally:
        write(out/'source-receipt.json',audit)
    need(audit['auth_pass'] and audit['inventory_pass'] and audit['small_file_pass'] and audit['full_archive_pass'],'C1 not qualified; see sanitized source receipt')
def main():
    p=argparse.ArgumentParser();p.add_argument('--request',type=P,required=True);p.add_argument('--out',type=P,required=True);a=p.parse_args();r=json.loads(a.request.read_text());validate_req(r);probe(r,a.out)
if __name__=='__main__':
    try:main()
    except ProbeFailure as e:raise SystemExit(str(e)) from None
