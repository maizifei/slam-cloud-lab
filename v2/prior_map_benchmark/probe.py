"""Public assets only. Never export tokens, data payloads, or redirected URLs."""
from pathlib import Path
import urllib.request, json, hashlib, zipfile, io, os, sys, time, re
from urllib.parse import quote
def read(url,limit=16000000):
    for trial in range(3):
        try:
            req=urllib.request.Request(url,headers={'User-Agent':'slam-cloud-lab/1.0'})
            with urllib.request.urlopen(req,timeout=60) as r:
                data=r.read(limit+1)
                if len(data)>limit:raise ValueError('size')
                return data
        except Exception:
            if trial==2:raise
            time.sleep(2**trial)
def describe(b):
    return dict(size=len(b),sha256=hashlib.sha256(b).hexdigest())
def jeplo(d):
    root='https://huggingface.co'
    name='ASIG-Lab/JEPLO-Dataset'
    info=json.loads(read(f'{root}/api/datasets/{name}?blobs=true'))
    rev=info['sha']
    d['revision']=rev
    wanted=('EIL_Mix','EIL_Box','EIL_Stairs','EIL_Mask1','EIL_Mask2')
    files=[f for f in info['siblings'] if any(s in f['rfilename'] for s in wanted)]
    d['files']=[dict(path=f['rfilename'],size=f.get('size'),blob=f.get('blobId'),lfs_sha=(f.get('lfs') or {}).get('sha256')) for f in files]
    d['gt']={}
    for f in files:
        p=f['rfilename']
        if p.startswith('gt/') and p.endswith(('.txt','.tum','.csv')):
            b=read(f"{root}/datasets/{name}/resolve/{rev}/"+quote(p))
            rows=[x.split() for x in b.decode().splitlines() if x and not x.startswith('#')]
            assert len(rows)>10 and len(rows[0])==8
            d['gt'][p]=dict(**describe(b),rows=len(rows),first=rows[0][0],last=rows[-1][0])
    assert all(any(s in f['rfilename'] and f['rfilename'].startswith('bags/') for f in files) for s in wanted)
    assert len(d['gt'])>=5
def koide(d):
    base='https://zenodo.org/records/10122133/files/'
    locks={'gt.zip':'ab2a80dc1d06767b7c3ce1893f3020b0','map_outdoor_hard.ply':'562b607124bc31bbfc4c96eaaf47bbfb','map_outdoor_kidnap.ply':'562b607124bc31bbfc4c96eaaf47bbfb'}
    d['files']={}
    for p,md in locks.items():
        b=read(base+p+'?download=1',32000000)
        assert hashlib.md5(b).hexdigest()==md
        f=describe(b)
        if p.endswith('.ply'):
            header=b.split(b'end_header',1)[0].decode()
            f['vertices']=int(re.search(r'element vertex (\d+)',header)[1])
        else:
            z=zipfile.ZipFile(io.BytesIO(b))
            f['poses']={x:len(z.read(x).splitlines()) for x in z.namelist() if 'outdoor' in x and not x.startswith('__')}
            assert f['poses']
        d['files'][p]=f
def tiers(d):
    b=read('https://raw.githubusercontent.com/TIERS/multi_modal_lidar_dataset/main/README.md')
    d['readme']=describe(b)
    d['signals']={k:k.encode() in b for k in ['IndoorOffice1','IndoorOffice2','/mid360/livox/lidar','/ouster/points','/vrpn_client_node/unitree_b1/pose']}
    assert all(d['signals'].values())
def main():
    out=Path('evidence');out.mkdir(exist_ok=True)
    for name,f in [('D03',jeplo),('D04',koide),('D05',tiers)]:
        d=dict(id=name,passed=False,formal_accuracy=False)
        try:
            f(d)
            d['passed']=True
        except Exception as e:
            d['error']=type(e).__name__
            d['http']=getattr(e,'code',None)
        (out/(name+'.json')).write_text(json.dumps(d,indent=2)+'\n')
        print(name,d.get('error','ok'),d.get('http'),len(d.get('files',[])),len(d.get('gt',{})),flush=True)
if __name__=='__main__': main()
