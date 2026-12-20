#!/usr/bin/env python3
"""Quick lookup from a checkout of evidence/v2/v2-ledger."""
import argparse,json,pathlib
p=argparse.ArgumentParser()
p.add_argument('ledger',type=pathlib.Path)
p.add_argument('query',nargs='?',default='')
p.add_argument('--status')
p.add_argument('--details',action='store_true')
a=p.parse_args()
idx=json.loads((a.ledger/'index.json').read_text())
byrun={}
for x in idx['artifacts']:byrun.setdefault(x['run_id'],[]).append(x)
for r in idx['runs']:
    artifacts=byrun.get(r['id'],[])
    related=[x for x in artifacts if x.get('attempt') in (None,r['attempt'])]
    vals=[str(r.get(k,'')) for k in ('id','name','head_branch','head_sha','conclusion')]
    vals.extend(str(x.get(k,'')) for x in related for k in ('id','name','experiment_id'))
    if a.status and r['conclusion']!=a.status:continue
    if not all(q.lower() in ' '.join(vals).lower() for q in a.query.split()):continue
    print(f"{r['id']}/{r['attempt']} {r['conclusion']} {r['head_branch']} {r['head_sha'][:10]} {r['name']}")
    if a.details:
        for x in related:
            print(' ',x['id'],x['name'],x['archive_status'],'files='+str(x['compact_file_count']),'expires='+x['expires_at'],'url='+x['url'])
            path=a.ledger/'artifacts'/str(x['id'])/'manifest.json'
            if path.is_file():
                data=json.loads(path.read_text())
                for f in data.get('files',[]):print('    ',f['path'],f['sha256'][:12])
