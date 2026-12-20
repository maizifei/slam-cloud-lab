#!/usr/bin/env python3
"""Keep the original Run14-derived products recoverable in Actions, without putting them into Git."""
import argparse,datetime,hashlib,json,os,pathlib,subprocess,tempfile,zipfile
UTC=datetime.timezone.utc
NAME='v2-map-recovery'
def sha(data):return 'sha256:'+hashlib.sha256(data).hexdigest()
def verify_inner(data,spec):
    if sha(data)!=spec['digest']:raise ValueError('original product digest mismatch')
    import io
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        if z.testzip() is not None:raise ValueError('damaged original product')
def unpack_checkpoint(outer,spec,dest):
    with zipfile.ZipFile(outer) as z:
        names=set(z.namelist())
        expected={f"artifact-{a['id']}.zip" for a in spec['artifacts']}|{'manifest.json'}
        if names!=expected or len(z.infolist())!=len(expected):raise ValueError('unexpected checkpoint members')
        for a in spec['artifacts']:
            n=f"artifact-{a['id']}.zip"
            if z.getinfo(n).file_size>50*1024**2:raise ValueError('oversized preserved ZIP')
            data=z.read(n);verify_inner(data,a);(dest/n).write_bytes(data)
def gh_download(repo,aid,path,expected):
    with path.open('wb') as f:subprocess.run(['gh','api',f'repos/{repo}/actions/artifacts/{aid}/zip'],stdout=f,check=True)
    if sha(path.read_bytes())!=expected:raise ValueError('outer artifact digest mismatch')
def main():
    p=argparse.ArgumentParser()
    p.add_argument('--repo',required=True);p.add_argument('--spec',type=pathlib.Path,required=True)
    p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--github-output',type=pathlib.Path,required=True)
    p.add_argument('--force',action='store_true');a=p.parse_args()
    spec=json.loads(a.spec.read_text());a.out.mkdir(parents=True,exist_ok=True)
    pages=json.loads(subprocess.check_output(['gh','api','--paginate','--slurp',f'repos/{a.repo}/actions/artifacts?per_page=100&name={NAME}'],text=True))
    rows=[x for page in pages for x in page['artifacts'] if x['name']==NAME and not x['expired']]
    rows.sort(key=lambda x:x['created_at'],reverse=True)
    now=datetime.datetime.now(UTC);latest=rows[0] if rows else None
    if latest and not a.force and datetime.datetime.fromisoformat(latest['expires_at'].replace('Z','+00:00'))-now>datetime.timedelta(days=21):
        print('Recovery artifact',latest['id'],'valid beyond next renewal window',latest['expires_at'])
        a.github_output.open('a').write('renew=false\n');return
    source=None
    for r in rows:
        try:
            with tempfile.TemporaryDirectory() as td:
                f=pathlib.Path(td)/'outer.zip';gh_download(a.repo,r['id'],f,r['digest'])
                unpack_checkpoint(f,spec,a.out)
            source={'kind':'previous_checkpoint','artifact_id':r['id'],'digest':r['digest']};break
        except (OSError,ValueError,KeyError,zipfile.BadZipFile,subprocess.CalledProcessError):
            print('Recovery candidate failed verification:',r['id'])
    if source is None:
        for x in spec['artifacts']:
            dest=a.out/f"artifact-{x['id']}.zip"
            gh_download(a.repo,x['id'],dest,x['digest']);verify_inner(dest.read_bytes(),x)
        source={'kind':'original_artifacts'}
    (a.out/'manifest.json').write_text(json.dumps({**spec,'recovered_from':source},indent=2)+'\n')
    print('Preserved exact ZIPs from',source)
    a.github_output.open('a').write('renew=true\n')
if __name__=='__main__':main()
