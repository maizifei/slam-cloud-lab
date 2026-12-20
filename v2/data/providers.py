"""Source acquisition only. No HF/LIO, conversion, or estimator parameters."""
import os
import pathlib
import tempfile
import sys
from common import *

def hf(spec):
    s=spec['sequence_lock']; seq=spec['sequence']; lock=spec['source']
    P('data').mkdir(exist_ok=True)
    require_space(s['bytes']+12*1024**3)
    url=lock['public_url']+'/resolve/'+lock['revision']+'/ros2/'+seq+'/'+seq+'.db3'
    run('curl','--fail','--location','--retry','3','--max-time','3600','--max-filesize',s['bytes'],'-o','data/source.db3',url)
    require(P('data/source.db3').stat().st_size==s['bytes'] and digest('data/source.db3')==s['sha256'],'raw source mismatch')
    run('git','clone',lock['eval_repo'],'data/eval')
    run('git','-C','data/eval','checkout','--detach',lock['eval_revision'])
    require(subprocess.check_output(['git','-C','data/eval','rev-parse','HEAD'],text=True).strip()==lock['eval_revision'],'reference revision mismatch')
    return {'provider':'huggingface','revision':lock['revision'],'raw_sha256':s['sha256'],'raw_bytes':s['bytes'],'reference_revision':lock['eval_revision']}

def kaggle(spec):
    seq=spec['sequence']
    env=dict(os.environ,MSN_SEQUENCE=seq,EVIDENCE='evidence/run13c1')
    with tempfile.NamedTemporaryFile() as out:
        env['GITHUB_OUTPUT']=out.name
        run(sys.executable,'experiments/run13c/inventory.py',env=env)
    now=P('evidence/run13c1')
    prior=ROOT/'datasets/evidence/2026-12-19/msn-inventory'
    for name in ('volume_manifest.json','archive_members.json'):
        require(read(now/name)==read(prior/name),'archive source changed: '+name)
    chosen=[x for x in read(now/'sequence_audit.json') if x['sequence']==seq and x['eligible']]
    require(len(chosen)==1,'sequence missing or ineligible')
    # Rename rather than copy full inventory; extraction checks its recorded paths.
    now.rename('inventory')
    write('inventory/selection.json',chosen)
    run(sys.executable,'experiments/run13c/fetch_selected.py',env=env)
    raw=P('msn_data/msn-de-campus/extracted')/seq
    files={str(p.relative_to(raw)):digest(p) for p in sorted(raw.rglob('*')) if p.is_file()}
    locked=spec['sequence_lock'].get('raw_file_sha256')
    if locked is not None:require(files==locked,'Kaggle raw payload hashes differ from frozen cold source')
    return {'provider':'kaggle','volume_manifest_sha256':digest('inventory/volume_manifest.json'),'central_directory_sha256':digest('inventory/archive_members.json'),'raw_file_sha256':files,'verification':'fresh archive directory lock + ZIP CRC and sidecar SHA256'}

def onedrive(spec):
    """Keep secrets out of subprocess args/output and do not pass them into conversion."""
    seq=spec['sequence']; lock=spec['source']
    secret=os.environ.pop('RCLONE_CONFIG_TEXT','')
    require(bool(secret),'missing rclone config for cold recovery')
    P('report').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        cfg=P(td)/'rclone.conf'; cfg.write_text(secret); cfg.chmod(0o600)
        args=['rclone','--config',str(cfg)]
        flags=['--onedrive-drive-id',lock['drive_id'],'--onedrive-root-folder-id',lock['root_folder_id']]
        env={k:v for k,v in os.environ.items() if k!='RCLONE_CONFIG_TEXT'}
        rows=json.loads(subprocess.check_output(args+['lsjson',lock['remote']+':',*flags,'--recursive'],env=env))
        rows=sorted([x for x in rows if not x['IsDir'] and (x['Path'].startswith(seq+'/') or x['Path']=='calibration.yaml')],key=lambda x:x['Path'])
        require(sum(x['Path'].endswith('.bag') for x in rows)==1,'bag selection failed')
        for r in rows:
            p=P(r['Path']);require(not p.is_absolute() and '..' not in p.parts,'unsafe source path')
        P('report/source.json').write_text(json.dumps(rows,sort_keys=True))
        require(hashlib.sha256(bytes.fromhex(digest('report/source.json'))).hexdigest()==lock['source_manifest_hashfiles_sha256'],'OneDrive manifest mismatch')
        P('report/selected.txt').write_text(''.join(x['Path']+'\n' for x in rows))
        require_space(sum(x['Size'] for x in rows)+20*1024**3)
        run(*args,'copy',lock['remote']+':','raw-onedrive',*flags,'--files-from','report/selected.txt','--transfers','4','--stats','60s',env=env)
    for r in rows:
        require((P('raw-onedrive')/r['Path']).stat().st_size==r['Size'],'raw file size mismatch')
    return {'provider':'onedrive-rclone','source_manifest_sha256':digest('report/source.json'),'verification':'locked remote manifest and downloaded sizes'}

PROVIDERS={'huggingface':hf,'kaggle':kaggle,'onedrive-rclone':onedrive}

def acquire(spec):
    receipt=PROVIDERS[spec['provider']](spec)
    write('source-receipt.json',dict(dataset=spec['dataset'],sequence=spec['sequence'],**receipt))
