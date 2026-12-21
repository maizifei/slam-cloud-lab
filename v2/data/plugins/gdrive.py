"""Read-only Google Drive provider: explicit scoped path and immutable file locks.

No dataset/ROS dependencies and no recursive personal Drive enumeration.
"""
import base64,configparser,hashlib,os,pathlib,re,shutil,subprocess
P=pathlib.Path
def require(ok,msg):
    if not ok:raise ValueError(msg)
def digest(path,method):
    with path.open('rb') as f:return hashlib.file_digest(f,method).hexdigest()
def relative(path):
    require(isinstance(path,str) and path and not path.startswith('/') and '\\' not in path and ':' not in path and all(x not in ('','.','..') for x in path.split('/')) and all(ord(c)>=32 for c in path),'unsafe provider path')
    return path
def config(raw,remote):
    require(bool(re.fullmatch('[A-Za-z0-9_-]+',remote)),'invalid remote')
    candidates=[raw]
    try:candidates.append(base64.b64decode(raw.strip(),validate=True).decode())
    except (ValueError,UnicodeError):pass
    for t in candidates:
        c=configparser.ConfigParser(interpolation=None)
        try:c.read_string(t)
        except configparser.Error:continue
        if c.has_section(remote) and c.get(remote,'type',fallback='')=='drive':return t
    raise ValueError('missing or unsupported rclone configuration')
def acquire(source,locks,root,secret,report):
    require(source['provider']=='gdrive-rclone','unsupported provider')
    remote=source['remote'];directory=relative(source['dataset_directory'])
    require(len({x['path'] for x in locks})==len(locks)>0,'duplicate file lock')
    root.mkdir(mode=0o700);conf=root/'rclone.conf';conf.touch(mode=0o600)
    receipt=[];paths={}
    try:
        conf.write_text(config(secret,remote));del secret
        for i,lock in enumerate(locks):
            p=relative(lock['path']);n=lock['bytes']
            require(isinstance(n,int) and 0<n<=16*1024**3 and re.fullmatch('[a-f0-9]{64}',lock['sha256']) and re.fullmatch('[a-f0-9]{32}',lock['md5']),'invalid immutable source lock')
            require(shutil.disk_usage(root).free>n+1024**3,'acquisition disk budget')
            dst=root/('file-'+str(i)+P(p).suffix)
            try:
                proc=subprocess.run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--low-level-retries','3','--contimeout','15s','--timeout','90s','copyto',remote+':'+directory+'/'+p,str(dst)],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,timeout=3000)
            except subprocess.TimeoutExpired:raise ValueError('rclone timeout') from None
            if proc.returncode:
                err=proc.stderr.decode(errors='replace').lower()
                status='quota' if 'quota' in err or 'rate limit' in err else 'auth_or_permission' if any(x in err for x in ('permission','unauthorized','oauth','403','401')) else 'not_found' if 'not found' in err else 'command_failed'
                raise ValueError('rclone '+status)
            require(dst.is_file() and not dst.is_symlink() and dst.stat().st_size==n and digest(dst,'md5')==lock['md5'] and digest(dst,'sha256')==lock['sha256'],'source lock mismatch')
            receipt.append(dict(lock));paths[p]=dst;report(receipt)
    finally:conf.unlink(missing_ok=True)
    return paths
