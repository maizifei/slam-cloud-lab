"""Run all algorithms serially per runner. Input paths are never logged to the artifacts."""
import os, csv, subprocess, time, sys, json, math, shutil
from pathlib import Path
from prepare import digest,read,MODES,prepare,HERE

def run_one(binary,map_file,tape,out,mode,cpu,*,leaf10=False):
    jobs=tape.read_text().splitlines()
    command=['taskset','-c',str(cpu),str(binary),mode,str(map_file)]
    if leaf10:command.append('--leaf10')
    stamp=time.monotonic()
    with tape.open('rb') as f, out.open('wb') as g:
        res=subprocess.run(command,stdin=f,stdout=g,stderr=subprocess.PIPE,timeout=360)
    log=res.stderr.decode(errors='replace').splitlines()
    if res.returncode:
        print('ERROR',res.returncode,mode,log[-4:])
        raise RuntimeError('matcher failed')
    receipts=[l.split() for l in log if l.startswith('RECEIPT ')]
    assert len(receipts)==1
    _,label,n,nt,setup,rss=receipts[0]
    rows=list(csv.DictReader(out.open()))
    assert mode==label and len(rows)==len(jobs)==int(n)
    for a,b in zip(rows,jobs):
        assert [a['case_id'],a['ns']]==b.split()[:2]
        assert all(math.isfinite(float(v)) for k,v in a.items() if k!='case_id')
        assert int(a['accepted'])==(int(a['basic']) and int(a['planes'])>=100 and float(a['ratio'])>=.001)
        assert float(a['wall_ms'])>0 and float(a['cpu_ms'])>0
        assert int(a['finite']) or not int(a['accepted'])
    print(out.name,n,'rows',sum(int(a['accepted']) for a in rows),'accepted',round(time.monotonic()-stamp,1),'s',flush=True)
    return dict(mode=mode,rows=int(n),target_points=int(nt),setup_ms=float(setup),rss_peak_kib=int(rss),warnings=len(log)-1,
        csv_sha256=digest(out),wall_s=time.monotonic()-stamp)
def main(raw,work,out,rep):
    spec=read(HERE/'replay-request.json')
    binary=work/'match'
    assert digest(binary)==spec['binary_sha256']
    subprocess.run([binary,'--self-test'],check=True)
    tape=work/'tape'
    if rep==1:prepare(raw,tape)
    out.mkdir(parents=True,exist_ok=True)
    os.environ.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',OMP_DYNAMIC='FALSE')
    cpu=min(os.sched_getaffinity(0))
    meta=read(tape/'identity.json')
    meta.update(binary_digest=digest(binary),rep=rep,cpu=cpu,source_commit=os.environ.get('GITHUB_SHA'),
        runner=os.environ.get('ImageVersion'),arch=next(l.split(':')[-1].strip() for l in Path('/proc/cpuinfo').read_text().splitlines() if 'model name' in l),
        methods=[],promotion=False,formal_accuracy=False)
    a=(rep-1)*2
    for m in MODES[a:]+MODES[:a]:
        result=run_one(binary,raw/'full/map.pcd',tape/'nominal.txt',out/(m+'.csv'),m,cpu)
        if rep==1:
            result['stress']=run_one(binary,raw/'full/map.pcd',tape/'perturbed.txt',out/(m+'-stress.csv'),m,cpu)
        meta['methods'].append(result)
        (out/'receipt.json').write_text(json.dumps(meta,indent=2)+'\n')
    assert len(set(x['target_points'] for x in meta['methods']))==1
if __name__=='__main__':main(*map(Path,sys.argv[1:4]),int(sys.argv[4]))
