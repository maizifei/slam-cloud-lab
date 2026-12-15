"""Extract one selected sequence per runner using the verified split ZIP64 reader."""
import os,sys,json,pathlib,shutil
sys.path.insert(0,'experiments/run13a')
import download as d
from split_reader import SplitZip
E=pathlib.Path('evidence/run13a');E.mkdir(parents=True,exist_ok=True)
slug='msn-de-open-sky'
rows=d.list_files(slug);rows=sorted(rows,key=lambda r:r['name'])
assert [r['name'] for r in rows]==[f'open-sky.z{i:02d}' for i in range(5)]
assert sum(d.size(r) for r in rows)==8794059151
expected=json.load(open('previous/run13a/kaggle_manifest.json'))
hashes={pathlib.Path(r['path']).name:r['sha256'] for r in expected['downloads']}
downloads=[]
for r in rows:
    a=d.download(slug,r);assert a['sha256']==hashes[r['name']],'compared to B1 source hash'
    downloads.append(a)
    (E/'downloads.json').write_text(json.dumps(downloads,indent=2))
folder=d.DATA/slug;out=folder/'extracted';out.mkdir(exist_ok=True)
parts=[folder/f'open-sky.z{i:02d}' for i in range(1,5)]+[folder/'open-sky.z00']
with SplitZip(parts) as z:
    entries=z.directory();report=[]
    prefix=os.environ['MSN_SEQUENCE']+'/'
    chosen=[x for x in entries if x['name'].startswith(prefix) and (x['name'].endswith(('/GroundTruth.TXT','/config.yaml','.bag','.ubx')) or ('/GNSS/raw/rtk' in x['name'] and x['name'].endswith('.txt')))]
    bags=[x for x in chosen if x['name'].endswith('.bag')]
    assert len(bags)==1
    assert shutil.disk_usage(out).free>sum(x['bytes'] for x in chosen)+12*1024**3,'extraction disk budget'
    (E/'split_archive_members.json').write_text(json.dumps(entries,indent=2))
    for x in chosen:
        dst=out/x['name'];assert dst.resolve().is_relative_to(out.resolve())
        report.append(z.extract(x,dst))
(E/'extraction.json').write_text(json.dumps(report,indent=2))
for p in parts:p.unlink()
