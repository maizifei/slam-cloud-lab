"""Build exactly two 16-frame real-time D01 windows from the E01 frozen source tape."""
import sys,json,shutil
from pathlib import Path
from prepare import prepare,read,digest,HERE
def main(raw,out):
    tape=out/'tape';prepare(raw,tape)
    a=read(HERE/'anchors.json')['source_ns']
    lines=(tape/'nominal.txt').read_text().splitlines()
    ns=[x.split()[1] for x in lines]
    # 6th control timestamp in E01 is MS0008. No coordinates or accuracy results are read.
    target=str(a[5]);j=ns.index(target)
    spec=read(raw/'query/jobs.json')['jobs'];release={r['source_ns']:r['release_ns'] for r in spec}
    assert len(ns)==566 and str(spec[j]['source_ns'])==target
    f=out/'fixture';f.mkdir(parents=True);ref=out/'reference';ref.mkdir()
    shutil.copyfile(raw/'full/map.pcd',f/'map.pcd')
    records=[];refs={}
    selected=list(range(20,36))+list(range(j-8,j+8))
    assert len(set(selected))==32 and min(selected)>=0 and max(selected)<len(ns)
    for rank,i in enumerate(selected):
        _,t,path,*seed=lines[i].split()
        q=f'q{rank:02d}.pcd';shutil.copyfile(path,f/q)
        vals=list(map(float,seed))
        records.append(dict(rank=rank,index=i,ns=t,scan=q,split='screen',sha256=digest(f/q),
                            e02_seed=vals,release_ns=release[t],block=rank//16))
        refs[t]=vals # LIO initialized pose, deliberately NOT ground truth.
    summary=read(tape/'identity.json')
    lock=dict(dataset='D01',map_sha256=digest(f/'map.pcd'),frames=records,full_count=566,source='E01 frozen Construction 01->02',
              seed_source='initial GNSS then fixed local LIO',reference_kind='not truth; seed only',e01=summary,promotion=False)
    (f/'lock.json').write_text(json.dumps(lock,indent=2)+'\n')
    (ref/'reference.json').write_text(json.dumps(refs,indent=2)+'\n')
    shutil.rmtree(tape)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
