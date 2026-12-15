"""Restore exactly one complete Campus sequence after metadata-only preflight."""
import json,os,pathlib,shutil
from remote_split import RemoteSplit,manifest,RESERVE
E=pathlib.Path('evidence/run13c2/download');E.mkdir(parents=True,exist_ok=True)
I=pathlib.Path('inventory')
seq=os.environ['MSN_SEQUENCE']
selected=json.loads((I/'selection.json').read_text())
choice=next(x for x in selected if x['sequence']==seq and x['eligible'])
rows=manifest()
assert rows==json.loads((I/'volume_manifest.json').read_text()),'Kaggle archive manifest changed since preflight'
root=pathlib.Path('msn_data/msn-de-campus/extracted');out=root/seq
assert out.resolve().is_relative_to(root.resolve())
shutil.copytree(I/'sidecars'/seq,out,dirs_exist_ok=True)
# Check sidecar hashes inherited from the CRC-verified inventory extraction.
import hashlib
for report in json.loads((I/'extraction.json').read_text()):
    path=pathlib.PurePosixPath(report['path'])
    rel=path.relative_to('evidence/run13c1/sidecars')
    if str(rel).startswith(seq+'/'):
        with (root/rel).open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()==report['sha256']
with RemoteSplit(rows,E,mode='full') as z:
    entries=z.directory()
    assert entries==json.loads((I/'archive_members.json').read_text()),'ZIP central directory changed since preflight'
    bag=next(x for x in entries if x['name']==choice['bag'])
    ubx=[x for x in entries if x['name'].startswith(seq+'/GNSS/raw/') and x['name'].endswith('.ubx')]
    assert len(ubx)==1,'UBX timestamp verification needs exactly one raw file'
    assert shutil.disk_usage(root).free>max(2*bag['bytes']+RESERVE,bag['bytes']+2*2097152000+RESERVE),'not enough disk for raw plus conversion'
    report=[]
    for x in [*ubx,bag]:
        dst=root/x['name'];assert dst.resolve().is_relative_to(root.resolve())
        report.append(z.extract(x,dst))
        (E/'extraction.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
