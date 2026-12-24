import pathlib,sys,os,json,tempfile,subprocess,hashlib,math,collections
sys.path.insert(0,'v2/data/plugins')
from gdrive import config
mode=sys.argv[1]
out=pathlib.Path('c6-evidence');out.mkdir(exist_ok=True)
r={'task':mode,'executable':False,'semantic_admission':False,'files':[]}
try:
    with tempfile.TemporaryDirectory() as tmp:
        p=pathlib.Path(tmp)/'rclone.conf';p.touch(mode=0o600);p.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
        base=['rclone','--config',str(p),'--log-level','ERROR','--retries','1','--timeout','60s']
        root='gdrive:FusionPortableV2_dataset_release/'+('calibration_files' if mode=='B2' else 'groundtruth/traj')
        def call(args):
            x=subprocess.run(base+args,capture_output=True,timeout=120)
            if x.returncode:raise RuntimeError('remote_command_failed')
            return x.stdout
        rows=json.loads(call(['lsjson','--recursive','--files-only','--hash',root]))
        selected=[x for x in rows if x['Path'].lower().endswith(('.yaml','.md') if mode=='B2' else ('.txt',))]
        assert selected and sum(x['Size'] for x in selected)<50*1024**2
        for x in selected:
            data=call(['cat',root+'/'+x['Path']])
            assert len(data)==x['Size'] and hashlib.md5(data).hexdigest()==x['Hashes']['md5']
            item={'path':x['Path'],'bytes':len(data),'md5':hashlib.md5(data).hexdigest(),'sha256':hashlib.sha256(data).hexdigest()}
            if mode=='B2':
                import yaml
                if x['Path'].endswith('.yaml'):
                    try:
                        y=yaml.safe_load(data.decode().replace('%YAML:1.0','%YAML 1.1'))
                        item['parsed']=True;item['keys']=list(y) if isinstance(y,dict) else []
                        if isinstance(y,dict):item['config']=y
                    except Exception as e:item['parsed']=False;item['parse_error']=type(e).__name__
                else:item['documentation']=data.decode(errors='replace')
            else:
                lines=[l.split() for l in data.decode().splitlines() if l.strip() and not l.lstrip().startswith('#')]
                widths=collections.Counter(map(len,lines));item['columns']=dict(widths)
                try:
                    vals=[[float(v) for v in l] for l in lines]
                    assert vals and all(math.isfinite(v) for l in vals for v in l)
                    t=[l[0] for l in vals];item.update(rows=len(t),first_timestamp=t[0],last_timestamp=t[-1],nonincreasing=sum(b<=a for a,b in zip(t,t[1:])),finite=True)
                    if set(widths)=={8}:
                        q=[math.sqrt(sum(v*v for v in l[4:8])) for l in vals]
                        item.update(quaternion_norm_min=min(q),quaternion_norm_max=max(q),constant_quaternion=all(l[4:8]==vals[0][4:8] for l in vals))
                except (ValueError,AssertionError,IndexError):item['finite']=False
                item['independence']='unknown'
            r['files'].append(item)
        r['payload_inventory_pass']=len(r['files'])==len(selected)
except Exception as e:r['payload_inventory_pass']=False;r['error_type']=type(e).__name__
(out/'qualification.json').write_text(json.dumps(r,indent=2,default=str))
print(json.dumps({k:v for k,v in r.items() if k!='files'}|{'file_count':len(r['files']),'summary':[{k:v for k,v in f.items() if k not in ('config','documentation')} for f in r['files']]},default=str))
sys.exit(0 if r['payload_inventory_pass'] else 1)
