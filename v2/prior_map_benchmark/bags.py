"""Read-only access and time audit for public development sequences, no map qualification."""
import csv, hashlib, io, json, math, os, re, shutil, sqlite3, statistics, struct, subprocess, sys, tempfile, zipfile
from bisect import bisect_left
from pathlib import Path
from decimal import Decimal
HERE=Path(__file__).parent
def read(p):return json.loads((HERE/p).read_text())
def acquire(url,dst,sha=None,md5=None):
    subprocess.run(['curl','--silent','--show-error','--fail','--location','--retry','3','--max-time','480','--max-filesize','2400000000',url,'-o',str(dst)],check=True)
    def hashof(algo):
        with dst.open('rb') as f:return hashlib.file_digest(f,algo).hexdigest()
    actual=hashof('sha256')
    if sha: assert actual==sha, dst.name
    if md5: assert hashof('md5')==md5,dst.name
    return {'name':dst.name,'size':dst.stat().st_size,'sha256':actual}
def gt_rows(data):
    return [(int(Decimal(f[0])*10**9),list(map(float,f[1:8]))) for f in (l.split() for l in data.decode().splitlines()) if f and not f[0].startswith('#')]
def describe(t):
    assert len(t)>5
    gaps=[(b-a)*1e-6 for a,b in zip(t,t[1:])]
    return dict(n=len(t),start_ns=str(t[0]),end_ns=str(t[-1]),seconds=round((t[-1]-t[0])*1e-9,6),
                non_increasing=sum(x<=0 for x in gaps),median_ms=round(statistics.median(gaps),6),max_gap_ms=round(max(gaps),6))
def audit(paths,gt):
    topics={};files=[];streams={}
    for p in paths:
        db=sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
        db.execute("PRAGMA trusted_schema=OFF")
        this={}
        for i,name,typ,ser in db.execute("SELECT id,name,type,serialization_format FROM topics"):
            num=db.execute('SELECT count(*) FROM messages WHERE topic_id=?',(i,)).fetchone()[0]
            this[name]=dict(type=typ,serialization=ser,rows=num)
            if not num or not typ.endswith(('/CustomMsg','/PointCloud2','/Imu')):continue
            assert ser=='cdr'
            times=[];deltas=[]
            for bag,head in db.execute('SELECT timestamp,substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY timestamp,id',(i,)):
                assert head[:2]==b'\x00\x01'
                sec,nano=struct.unpack_from('<iI',head,4)
                assert nano<10**9
                ts=sec*10**9+nano
                times.append(ts);deltas.append((bag-ts)*1.e-6)
            key=name+' '+typ
            streams.setdefault(key,[]).extend(times)
            this[name]['header']=describe(times)
            this[name]['median_bag_minus_header_ms']=round(statistics.median(deltas),4)
        db.close()
        files.append(dict(name=p.name,topics=this))
    t=[r[0] for r in gt]
    valid=[s for s,x in gt if len(x)==7 and all(map(math.isfinite,x)) and abs(sum(k*k for k in x[3:])-1)<.01]
    assert len(valid)>10
    q=sorted(set(valid))
    combined={}
    for key,a in streams.items():
        coverage=0
        for v in a:
            j=bisect_left(q,v)
            coverage+=int((j<len(q) and q[j]==v) or (0<j<len(q) and q[j]-q[j-1]<=30_000_000))
        combined[key]={**describe(a),'gt_bracket_30ms':coverage,'bracket_fraction':round(coverage/len(a),6)}
    imu=[d for k,d in combined.items() if k.endswith('/Imu')]
    lid=[d for k,d in combined.items() if not k.endswith('/Imu')]
    assert imu and lid
    return dict(bags=files,gt=describe(t),valid_gt=len(valid),streams=combined,
                time_overlap_candidate=any(d['bracket_fraction']>.8 for d in lid),
                independent_map_provenance_verified=False,formal_accuracy=False)
def jeplo(seq,temp,receipt):
    lock=read('D03.json')
    root='https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset/resolve/'+lock['revision']+'/'
    v=next(x for x in lock['files'] if x['path'].endswith('/'+seq+'_0.db3'))
    bag=temp/(seq+'.db3')
    receipt['bag']=acquire(root+v['path'],bag,sha=v['lfs_sha'])
    assert receipt['bag']['size']==v['size']
    key='gt/'+seq+'.txt'
    gt=temp/(seq+'.txt')
    receipt['reference']=acquire(root+key,gt,sha=lock['gt'][key]['sha256'])
    return [bag],gt_rows(gt.read_bytes())
def koide(temp,receipt):
    base='https://zenodo.org/records/10122133/files/'
    def get(name,md):
        path=temp/name
        receipt[name]=acquire(base+name+'?download=1',path,md5=md)
        return path
    gtzip=get('gt.zip','ab2a80dc1d06767b7c3ce1893f3020b0')
    assert receipt['gt.zip']['sha256']==read('D04.json')['files']['gt.zip']['sha256']
    with zipfile.ZipFile(gtzip) as z:gt=gt_rows(z.read('gt/traj_lidar_outdoor_hard_01.txt'))
    bags=[]
    for suffix,md in [('a','d126024c8f310c2c48239f136d7e0ed0'),('b','d397c28cca763d34844189cb73de8e02')]:
        path=get('outdoor_hard_01'+suffix+'.zip',md)
        with zipfile.ZipFile(path) as z:
            entries=[x for x in z.infolist() if x.filename.endswith('.db3') and not x.filename.startswith('__')]
            receipt[path.name]['db3_entries']=len(entries)
            assert entries and sum(x.file_size for x in entries)<9_000_000_000
            for i,f in enumerate(entries):
                dest=temp/(suffix+str(i)+'.db3')
                with z.open(f) as r,dest.open('wb') as w:shutil.copyfileobj(r,w)
                bags.append(dest)
        path.unlink()
    return bags,gt
def main(seq):
    out=Path('evidence');out.mkdir(exist_ok=True)
    d={'sequence':seq,'qualified_input':False,'formal_accuracy':False}
    try:
        with tempfile.TemporaryDirectory() as t:
            files,gt=koide(Path(t),d) if seq=='hard01' else jeplo(seq,Path(t),d)
            d.update(audit(files,gt))
            print(seq,d['streams'])
            d['qualified_input']=True
    finally:
        (out/(seq+'.json')).write_text(json.dumps(d,indent=2)+'\n')
if __name__=='__main__':main(sys.argv[1])
