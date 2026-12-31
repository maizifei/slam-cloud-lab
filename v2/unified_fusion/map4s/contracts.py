"""Bind historical qualified normalization, without altering frozen decoder/estimator."""
import json,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
def read(p):return json.loads(Path(p).read_text())
def write(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def apply(seq,qroot,intake,control):
    a=read(qroot/'qualification.json');b=read(qroot/'source-lock.json');c=read(qroot/'conversion.json');r=read(intake/'report.json')
    role='source' if seq.endswith('1') else 'query';x=r[role]
    assert x['sequence']==a['sequence']==b['sequence']==seq and a['conversion_pass'] and c['terminal_empty_audit']['interior_pass']
    assert x['remote_size']==b['source_bytes'] and x['expected_sha256']==b['source_sha256'] and x['revision']==b['source_revision']
    assert b['reference_sha256']==r['survey']['official_hashes'][seq] and c['invalid_lidar_count']==(0 if role=='source' else 573)
    assert c['imu_scale_to_si']==1.0 and [c['written'][k] for k in ('/livox/lidar','/livox/imu','/gnss/fix')]==a['counts']
    f=control/'v2/data/catalog.json';d=read(f);s=d['datasets']['rtk-slam']['sequences']
    if seq not in s:s[seq]=dict(sequence=seq,bytes=b['source_bytes'],sha256=b['source_sha256'],lidar_count=a['counts'][0],counts=a['counts'],terminal_empty_count=573)
    assert s[seq]['counts']==a['counts'] and s[seq]['bytes']==b['source_bytes'] and s[seq]['sha256']==b['source_sha256']
    write(f,d)
    f=control/'v2/data/normalizers.py';t=f.read_text()
    old="run(sys.executable,'scripts/convert_bag.py','data/source.db3',f'data/eval/data/{seq}/rtk.txt','data/converted','--duration','0','--evidence',out)"
    assert t.count(old)==1
    t=t.replace(old,old[:-1]+", *(['--allow-invalid-lidar','--terminal-empty-gt',f'data/eval/ground_truth/{seq}.csv'] if s.get('terminal_empty_count') else []))")
    assert t.count("a['invalid_lidar_count']==0")==1
    t=t.replace("a['invalid_lidar_count']==0","a['invalid_lidar_count']==s.get('terminal_empty_count',0) and (not s.get('terminal_empty_count') or (a['terminal_empty_audit']['classified'] and a['terminal_empty_audit']['interior_invalid_count']==0))",1)
    f.write_text(t)
    print('Qualified historical source and conversion, independent runtime; terminal invalid count:',c['invalid_lidar_count'])
if __name__=='__main__':apply(sys.argv[1],*map(Path,sys.argv[2:]))
