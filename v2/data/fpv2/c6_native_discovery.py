import sys,os,json,pathlib,tempfile,shutil
sys.path.insert(0,'v2/data/plugins')
from gdrive import config
from inspect_source import members,ros1,ros2
from probe import run,digest,need
P=pathlib.Path
seq=sys.argv[1]
j=json.loads(P('v2/data/fpv2/c6a-source-inventory.json').read_text())
a=next(x for x in j['archives'] if x['sequence']==seq)
out=P('c6-evidence');out.mkdir(exist_ok=True)
r={'sequence':seq,'discovery_pass':False,'executable':False,'source_lock':a}
try:
    with tempfile.TemporaryDirectory(dir='.') as td:
        tmp=P(td).resolve();conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
        archive=tmp/'source.7z'
        need(shutil.disk_usage(tmp).free>a['bytes']+1024**3,'download disk budget')
        r['stage']='download'
        run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--timeout','90s','copyto','gdrive:FusionPortableV2_dataset_release/'+a['path'],str(archive)],3000)
        conf.unlink()
        r['stage']='source_hash_verification'
        need(archive.stat().st_size==a['bytes'] and digest(archive,'md5')==a['md5'] and digest(archive,'sha256')==a['sha256'],'source lock mismatch')
        r['payload_verified']=True
        r['stage']='archive_listing'
        entries=members(run(['7z','l','-slt','-ba',str(archive)],300).decode())
        r['members']=entries
        bags=[b for b in entries if not b['directory'] and P(b['path']).suffix.lower() in ('.bag','.db3')]
        need(0<len(bags)<=8,'unsupported archive')
        total=sum(b['bytes'] for b in bags)
        r['extract_bytes']=total;r['free_before_extract']=shutil.disk_usage(tmp).free
        need(r['free_before_extract']>total+2*1024**3,'extraction disk budget')
        dst=tmp/'extracted';dst.mkdir()
        r['bags']=[]
        for b in bags:
            r['stage']='extract'
            run(['7z','x','-y','-spd','-o'+str(dst),str(archive),b['path']],1800)
            p=dst/b['path']
            need(p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(dst) and p.stat().st_size==b['bytes'],'member mismatch')
            r['stage']='bag_hash_and_index'
            r['bags'].append(dict(b,sha256=digest(p,'sha256'),topics=ros1(p) if p.suffix.lower()=='.bag' else ros2(p)))
            p.unlink()
        r['stage']='complete'
        r['discovery_pass']=True
except Exception as e:r['error_type']=type(e).__name__;r['error']=str(e)[:200] if type(e).__name__=='ProbeFailure' else 'see stage evidence';r['error_location']=__import__('traceback').extract_tb(e.__traceback__)[-1].lineno
(out/'qualification.json').write_text(json.dumps(r,indent=2))
print(json.dumps(r))
sys.exit(0 if r['discovery_pass'] else 1)
