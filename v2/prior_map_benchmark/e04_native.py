"""Run locked E04 native geometry. Outputs relative pose only; no reference coordinates in results."""
from pathlib import Path
from collections import defaultdict
import csv,json,sys,os,subprocess,time,math,tempfile
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import read,digest,pose,HERE
from e04_mutate import generate,SPEC
def write(p,rows):
    with p.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def vector(T):
    return np.r_[T[:3,3],R.from_matrix(T[:3,:3]).as_quat()]
def run(ds,mode,root,binary,frozen,out,tmp):
    manifest,maps,dyn,lock,refs=generate(root,ds,tmp)
    assert manifest==read(frozen/'manifest.json'), 'negative identity changed'
    req=read(HERE/'e04-run.json')
    assert digest(frozen/'manifest.json')==req['manifest_sha256'][ds]
    assert digest(HERE/'e04-integrity.json')==req['integrity_sha256']
    assert digest(binary)==SPEC['binary_sha256']
    assert os.environ.get('OMP_NUM_THREADS')=='1'
    jobs=defaultdict(list)
    expected={};base=root/'fixture'
    for c in SPEC['cases']:
        for f in lock['frames']:
            t=f['ns'];p=np.array(refs[t],dtype=float);s=p.copy()
            if c['seed']=='floor':s[:3]+=SPEC['geometry']['floor_shift_m']
            if c['seed']=='repeat':s[:3]+=SPEC['geometry']['repeat_shift_m']
            scan=base/f['scan'] if c['scan']=='clean' else dyn[t]
            key=(c['id'],t)
            assert key not in expected
            expected[key]=(f,p,s)
            jobs[c['map']].append(' '.join([c['id'],t,str(scan.resolve())]+[format(x,'.17g') for x in s]))
    out.mkdir(parents=True,exist_ok=True);data=[];runstats=[]
    for m,lines in jobs.items():
        t0=time.monotonic()
        proc=subprocess.run(['taskset','-c',str(min(os.sched_getaffinity(0))),str(binary),mode,str(maps[m])],
            input='\n'.join(lines)+'\n',text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=480)
        if proc.returncode!=0:
            raise RuntimeError(f'{m} native failure {proc.returncode}: {proc.stderr[-1600:]}')
        rr=[r.split() for r in proc.stderr.splitlines() if r.startswith('RECEIPT ')]
        assert len(rr)==1
        _,mode_seen,n,nt,setup,rss=rr[0]
        assert mode_seen==mode and len(lines)==int(n)
        rows=list(csv.DictReader(proc.stdout.splitlines()))
        assert len(rows)==len(lines)
        for row,line in zip(rows,lines):
            key=row['case_id'],row['ns']
            assert list(key)==line.split()[:2] and key in expected
            f,ref,seed=expected.pop(key)
            for k,v in row.items():
                if k!='case_id':assert math.isfinite(float(v)),(k,v,key)
            quality=int(row['finite'])*int(row['converged'])*int(float(row['overlap'])>=.45 and 0<=float(row['rmse_m'])<=.30)
            geom=int(int(row['planes'])>=100 and float(row['ratio'])>=.001)
            prior=int(float(row['shift_m'])<=2 and float(row['angle_deg'])<=15)
            assert int(row['basic'])==quality*prior and int(row['accepted'])==quality*prior*geom
            T=pose([float(row[k]) for k in 'x y z qx qy qz qw'.split()])
            D=np.linalg.inv(pose(ref))@T
            x=vector(D)
            age=(int(f['release_ns'])-int(f['ns']))*1e-6 if ds=='D01' else SPEC['metadata']['synthetic_release_ms']
            assert age>=0
            item=dict(case=key[0],ns=key[1],rank=f['rank'],map=m,geometry_accept=int(row['accepted']),finite=int(row['finite']),
                converged=int(row['converged']),quality=quality,geom=geom,prior=prior,points=int(row['points']),planes=int(row['planes']),
                ratio=float(row['ratio']),overlap=float(row['overlap']),rmse_m=float(row['rmse_m']),shift_m=float(row['shift_m']),
                correction_angle_deg=float(row['angle_deg']),wall_ms=float(row['wall_ms']),cpu_ms=float(row['cpu_ms']),
                fit_ms=float(row['fit_ms']),gate_ms=float(row['gate_ms']),release_ms=age,
                rel_xyz_m=float(np.linalg.norm(x[:3])),rel_angle_deg=float(R.from_quat(x[3:]).magnitude()*180/np.pi))
            item.update({k:float(v) for k,v in zip('dx dy dz qx qy qz qw'.split(),x)})
            data.append(item)
        runstats.append(dict(map=m,rows=len(rows),target_points=int(nt),setup_ms=float(setup),rss_peak_kib=int(rss),wall_s=time.monotonic()-t0,warning_lines=len(proc.stderr.splitlines())-1))
        print(ds,mode,m,len(rows),'accepted',sum(int(r['accepted']) for r in rows),round(time.monotonic()-t0,2),'s',flush=True)
    assert not expected and len(data)==32*len(SPEC['cases'])
    write(out/'native.csv',data)
    d=dict(dataset=ds,mode=mode,manifest_sha256=digest(frozen/'manifest.json'),fixture_lock_sha256=manifest['fixture_lock_sha256'],
        integrity_sha256=req['integrity_sha256'],binary_sha256=digest(binary),csv_sha256=digest(out/'native.csv'),
        runs=runstats,rows=len(data),runner=os.environ.get('ImageVersion'),revision=os.environ.get('GITHUB_SHA'),
        cpu_model=next(l.split(':',1)[1].strip() for l in Path('/proc/cpuinfo').read_text().splitlines() if l.startswith('model name')),promotion=False,complete=True)
    (out/'receipt.json').write_text(json.dumps(d,indent=2)+'\n')
if __name__=='__main__':
    ds,mode=sys.argv[1:3]
    with tempfile.TemporaryDirectory() as t:run(ds,mode,*map(Path,sys.argv[3:]),Path(t))
