import json, pathlib, os, sys, tempfile, subprocess, shutil
sys.path.insert(0,'v2/data/plugins')
from gdrive import config
j=json.loads(pathlib.Path('v2/data/fpv2/c6a-source-inventory.json').read_text())
mode=sys.argv[1]
out=pathlib.Path('c6-evidence');out.mkdir(exist_ok=True)
r={'task':mode,'executable':False,'payload_verified':False}
try:
    if mode=='A4':
        free=shutil.disk_usage('.').free
        r.update(free_bytes=free,large_files=[{'sequence':a['sequence'],'archive_bytes':a['bytes'],'archive_only_fits':free>a['bytes']+1024**3,'extracted_bytes':None,'admitted':False} for a in j['archives'] if a['bytes']>16*1024**3])
    else:
        with tempfile.TemporaryDirectory() as tmp:
            p=pathlib.Path(tmp)/'rclone.conf';p.touch(mode=0o600)
            p.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
            folder={'B':'calibration_files','C':'groundtruth/traj'}[mode]
            cmd=['rclone','--config',str(p),'--log-level','ERROR','--contimeout','15s','--timeout','60s','--retries','1','lsjson','--recursive','--files-only','--hash','gdrive:FusionPortableV2_dataset_release/'+folder]
            proc=subprocess.run(cmd,capture_output=True,timeout=180)
            if proc.returncode:raise RuntimeError('listing_failed')
            rows=json.loads(proc.stdout)
            r['files']=[{'path':x['Path'],'bytes':x['Size'],'hashes':x.get('Hashes',{})} for x in rows]
            if mode=='C':
                r['sequence_candidates']=[{'sequence':a['sequence'],'matching_paths':[x['Path'] for x in rows if pathlib.Path(x['Path']).stem in (a['sequence'],pathlib.Path(a['path']).stem)],'independence':'unknown'} for a in j['archives']]
            r['semantic_qualification']='pending_payload_review'
    r['inventory_pass']=True
except Exception as e:
    r['inventory_pass']=False;r['error_type']=type(e).__name__
finally:
    (out/'qualification.json').write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps(r,indent=2))
sys.exit(0 if r['inventory_pass'] else 1)
