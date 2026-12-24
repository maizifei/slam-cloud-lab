import json, os, pathlib, subprocess, tempfile, sys
sys.path.insert(0, 'v2/data/plugins')
from gdrive import config
j=json.loads(pathlib.Path('v2/data/fpv2/c6a-source-inventory.json').read_text())
out=pathlib.Path('c6a3-evidence');out.mkdir(exist_ok=True)
report={'experiment_id':'V2-06-C6-A3-R2','qualification_pass':False,'payload_verified':False,'executable':False,'checks':[]}
try:
    with tempfile.TemporaryDirectory() as tmp:
        p=pathlib.Path(tmp)/'rclone.conf'
        p.touch(mode=0o600)
        p.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
        proc=subprocess.run(['rclone','--config',str(p),'--log-level','ERROR','--contimeout','15s','--timeout','60s','--retries','1','lsjson','--files-only','--hash','gdrive:FusionPortableV2_dataset_release/sensor_data'],capture_output=True,timeout=180)
        if proc.returncode:
            err=proc.stderr.decode(errors='replace').lower()
            report['listing_failure']='auth_or_permission' if any(k in err for k in ('401','403','oauth','permission','unauthorized')) else 'not_found' if 'not found' in err else 'quota' if 'quota' in err else 'command_failed'
            raise RuntimeError('scoped_listing_failed')
        remote={x['Name']:x for x in json.loads(proc.stdout)}
        report['remote_count']=len(remote)
        report['hash_keys']=sorted({k for x in remote.values() for k in (x.get('Hashes') or {})})
        report['id_field_count']=sum(bool(x.get('ID')) for x in remote.values())
        for a in j['archives']:
            x=remote.get(a['path'].split('/')[-1],{})
            hashes={k.lower().replace('-',''):str(v).lower() for k,v in (x.get('Hashes') or {}).items()}
            check={'sequence':a['sequence'],'size_match':x.get('Size')==a['bytes'],'id_match':x.get('ID')==a['drive_file_id'],'md5_match':hashes.get('md5')==a['md5'],'sha256_match':hashes.get('sha256')==a['sha256'] if 'sha256' in hashes else None,'provider_size_eligible':a['bytes']<=16*1024**3}
            report['checks'].append(check)
        report['qualification_pass']=len(remote)==27 and len(report['checks'])==27 and all(c['size_match'] and c['id_match'] and c['md5_match'] and c['sha256_match'] is not False for c in report['checks'])
except Exception as e:
    report['error_type']=type(e).__name__
finally:
    (out/'qualification.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
sys.exit(0 if report['qualification_pass'] else 1)
