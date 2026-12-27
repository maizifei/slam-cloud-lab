"""Bounded public probes. No credentials, no bulk download, no implied admission."""
import concurrent.futures,json,urllib.request,urllib.parse,hashlib,pathlib,sys
OUT=pathlib.Path(sys.argv[1]);OUT.mkdir(parents=True,exist_ok=True)
CAP=1048576
def read(url,limit=CAP,range_=False):
    h={'User-Agent':'GLocBench/1 data-access-probe'}
    if range_:h['Range']=f'bytes=0-{limit-1}'
    with urllib.request.urlopen(urllib.request.Request(url,headers=h),timeout=25) as resp:
        b=resp.read(limit+1)
        return b[:limit],{'http':resp.status,'content_type':resp.headers.get('Content-Type',''),'content_range':resp.headers.get('Content-Range'),'bytes_sampled':min(len(b),limit),'prefix_sha256':hashlib.sha256(b[:limit]).hexdigest(),'complete':len(b)<=limit and resp.status==200}
def metadata(url):
    b,r=read(url);return json.loads(b),r
def sample(url):
    b,r=read(url,65536,True)
    html=b.lstrip().lower().startswith((b'<!doctype html',b'<html')) or 'text/html' in r['content_type']
    r['status']='html_only' if html else ('bounded_bytes_verified' if b else 'empty')
    if not html and b:
        r['prefix_hex']=b[:16].hex()
    return r
def jeplo():
    root='https://huggingface.co/api/datasets/ASIG-Lab/JEPLO-Dataset/tree/main'
    a,r=metadata(root+'?recursive=true&expand=false');files=[x for x in a if x.get('type')=='file']
    res={'metadata':r,'first_page_files':len(files),'sample_candidates':[(x['path'],x.get('size')) for x in files[:35]]}
    # Read actual GT and paired recorded-bag bytes, not merely message definitions.
    c=sorted([x for x in files if x['path'].startswith('gt/') and x.get('size',0)>0],key=lambda x:x['size'])
    if c:
        gt=c[0]['path'];base='https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset/resolve/main/'
        raw,r=read(base+urllib.parse.quote(gt),CAP)
        r['sample_path']=gt;r['first_nonempty_line']=next((l[:220] for l in raw.decode('utf-8').splitlines() if l.strip() and not l.startswith('#')),None)
        r['nonempty_lines']=sum(bool(l.strip()) and not l.startswith('#') for l in raw.decode('utf-8').splitlines())
        res['gt']=r
        seq=gt.split('/')[-1].rsplit('.',1)[0]
        bag=next((x['path'] for x in files if x['path'].startswith('bags/'+seq+'/') and x['path'].endswith('.db3')),None)
        if bag:res['bag']={'path':bag,**sample(base+urllib.parse.quote(bag))}
        meta='bags/'+seq+'/metadata.yaml'
        if any(x['path']==meta for x in files):res['rosbag_metadata']={'path':meta,**sample(base+urllib.parse.quote(meta))}
    return res
def koide():
    a,r=metadata('https://zenodo.org/api/records/10122133')
    files=a.get('files',[]);res={'metadata':r,'files':[(x.get('key'),x.get('size'),x.get('checksum')) for x in files]}
    c=sorted(files,key=lambda x:x.get('size',0))
    if c:
        res['selected']=c[0]['key'];res['sample']=sample(c[0]['links']['self'])
    return res
def site(url):
    b,r=read(url);r['status']='landing_page_only';return r
tasks={
 'JEPLO':jeplo,'Koide-hard':koide,
 'MCD-download':lambda:site('https://mcdviral.github.io/Download'),
 'MCD-GT':lambda:site('https://mcdviral.github.io/Groundtruth.html'),
 'HeLiPR':lambda:site('https://sites.google.com/view/heliprdataset/sequence'),
 'HeLiPR-PR':lambda:site('https://github.com/minwoo0611/HeLiPR-Place-Recognition'),
 'TIERS':lambda:site('https://github.com/TIERS/multi_modal_lidar_dataset'),
 'i2Nav':lambda:site('https://github.com/i2Nav-WHU/i2Nav-Robot'),
 'Mag4D':lambda:site('https://mag4d-dataset.github.io/Mag4d-Dataset/'),
 'FPV2':lambda:site('https://fusionportable.github.io/dataset/fusionportable_v2_data/'),
 '3D-BBS-author':lambda:sample('https://drive.google.com/uc?export=download&id=1JfdQjQ3-4qOmHtvYq8UafBCmbz45-F4Z'),
 'BEV-author-data':lambda:sample('https://drive.google.com/uc?export=download&id=1-oNthUKg4ysrbZ_sEjiylON9w93KCUT5')}
def run(k,f):
    try:return k,{'access_evidence':f(),'full_admission':False,'next_gate':'verify independent map/query, calibration, time, GT, license and hashes'}
    except Exception as e:return k,{'access_evidence':{'status':'blocked_or_unparsed','error':str(e)[:500]},'full_admission':False}
with concurrent.futures.ThreadPoolExecutor(max_workers=5) as ex:
    results=dict(ex.map(lambda x:run(*x),tasks.items()))
(OUT/'data-admission.json').write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
