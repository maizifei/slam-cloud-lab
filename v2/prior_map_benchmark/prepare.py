"""Validate D01 source artifacts and write a seed-only input tape. No control coordinates."""
import hashlib, json, sys, shutil, os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R

HERE=Path(__file__).parent
LOCK=json.loads((HERE/'inputs.json').read_text())
MODES=['K0','K1','K2','K3','K4','K1plain']
INPUTS=('full','source','query','full_native')
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path):return json.loads(path.read_text())
def pose(row):
    T=np.eye(4)
    T[:3,:3]=R.from_quat(row[3:]).as_matrix()
    T[:3,3]=row[:3]
    return T
def local(path):
    values={}
    for line in path.read_text().splitlines():
        f=line.split()
        t=int(f[0])
        assert t not in values
        values[t]=pose(list(map(float,f[1:])))
    assert len(values)==5867 and sorted(values)==list(values)
    return values
def verify(d,asset):
    files=[]
    for p in sorted(d.rglob('*')):
        assert not p.is_symlink()
        if p.is_file():files.append([p.relative_to(d).as_posix(),p.stat().st_size,digest(p)])
    assert len(files)==asset['extracted_file_count'],d
    assert sum(x[1] for x in files)==asset['extracted_bytes']
    assert hashlib.sha256(json.dumps(files,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()==asset['extracted_tree_sha256'],d
def prepare(raw,tape):
    for alias in INPUTS:verify(raw/alias,LOCK['inputs'][alias])
    tape.mkdir(parents=True,exist_ok=True)
    init=read(raw/'full_native/motion-init.json')
    georef=read(raw/'full/georef.json')
    assert digest(raw/'full/map.pcd')==georef['map_sha256']
    assert not init['query_truth_read'] and not georef['query_truth_read']
    assert digest(raw/'full/georef.json')==digest(raw/'query/georef.json')
    tm0=np.linalg.inv(pose(georef['enu_map']))@pose(init['enu_hf'])
    li=local(raw/'source/local.txt')
    jobs=read(raw/'query/jobs.json')['jobs']
    assert len(jobs)==566 and int(init['delivery_ns'])<int(jobs[0]['source_ns'])
    anchors=read(HERE/'anchors.json')
    base=[];stress=[]
    last=0
    for r in jobs:
        ns=int(r['source_ns'])
        assert ns>last and ns in li and ns<int(r['release_ns'])
        last=ns
        p=raw/'query/scans'/r['scan']
        assert digest(p)==r['scan_sha256']
        seed=tm0@li[ns]
        def task(case,dx=0.,dy=0.,yaw=0.):
            rot=R.from_euler('z',yaw,degrees=True)*R.from_matrix(seed[:3,:3])
            a=[*list(seed[:3,3]+[dx,dy,0]),*rot.as_quat()]
            return ' '.join([case,str(ns),str(p.resolve())]+[format(x,'.17g') for x in a])
        base.append(task('nominal'))
        if str(ns) in anchors['source_ns']:
            for case,(dx,dy,yaw) in anchors['offsets'].items():stress.append(task(case,dx,dy,yaw))
    assert len(stress)==128
    for name,rows in [('nominal',base),('perturbed',stress)]:
        (tape/(name+'.txt')).write_text('\n'.join(rows)+'\n')
    identity='\n'.join(' '.join(row.split()[:2]+row.split()[3:]) for row in base+stress)
    meta=dict(input_digests={k:LOCK['inputs'][k]['extracted_tree_sha256'] for k in INPUTS},
              map_sha256=georef['map_sha256'],seed_digest=hashlib.sha256(identity.encode()).hexdigest(),
              nominal=len(base),perturbed=len(stress),source_start=jobs[0]['source_ns'],source_end=jobs[-1]['source_ns'],
              truth_used_for_seed=False,history_map_updates_used=False)
    (tape/'identity.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(meta['seed_digest'],len(base),len(stress))
if __name__=='__main__':prepare(*map(Path,sys.argv[1:]))
