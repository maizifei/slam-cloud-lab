"""Prepare sparse, derived fixture from exact E02 input and timestamp/deskew policy.
Only public-data derived map and 32 scans, no original bags. Separate evaluator reference.
"""
import hashlib,shutil,tempfile,json,sys,os
from pathlib import Path
import numpy as np
import controlled,hard01
from prepare import HERE,digest,read
REQ=read(HERE/'e03-request.json')
def emit(ds,tmp,out,task,truth,counts):
    src=read(HERE/'evidence'/('jeplo_combined.json' if ds=='D03' else 'koide.json'))
    assert digest(tmp/'map.pcd')==src['map_sha256']
    lines=task.read_text().splitlines()
    ns=[int(x.split()[1]) for x in lines]
    assert ns==sorted(truth) and len(ns)==src['query']['used']==(207 if ds=='D03' else 208)
    n=REQ['sample']['screen']+REQ['sample']['reserve']
    selected=[((2*j+1)*len(lines))//(2*n) for j in range(n)]
    assert len(set(selected))==n
    fixture=out/'fixture';fixture.mkdir(parents=True)
    ref=out/'reference';ref.mkdir()
    shutil.copyfile(tmp/'map.pcd',fixture/'map.pcd')
    records=[];references={}
    for rank,i in enumerate(selected):
        case,stamp,path,*seed=lines[i].split()
        scan=f'q{rank:02d}.pcd'
        shutil.copyfile(path,fixture/scan)
        records.append(dict(rank=rank,index=i,ns=stamp,scan=scan,split='reserve' if rank%4==3 else 'screen',
                            sha256=digest(fixture/scan),e02_seed=list(map(float,seed))))
        references[stamp]=list(map(float,truth[int(stamp)]))
    lock=dict(dataset=ds,map_sha256=src['map_sha256'],frames=records,full_count=len(lines),counts=counts,
              e02_reference=src['map_sha256'],reference_generated_seeds=True,promotion=False,
              source=('https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset' if ds=='D03' else 'https://zenodo.org/records/10122133'),
              data_scope='derived public geometry for evaluation only')
    (fixture/'lock.json').write_text(json.dumps(lock,indent=2)+'\n')
    (ref/'reference.json').write_text(json.dumps(references,indent=2)+'\n')
    print('fixture',ds,len(records),'from',len(lines),lock['map_sha256'],flush=True)
def main(ds,out):
    assert ds in ('D03','D04')
    def capture(data,tmp,output,task,truth,counts,track,modes,**kw):
        emit(ds,tmp,out,task,truth,counts)
        data['trials']={}
    # Use the exact E02 preparation path; replace only the final execution stage.
    with tempfile.TemporaryDirectory() as t:
        temp=Path(t)
        if ds=='D03':
            controlled.run_config=capture
            controlled.test(ds,{},temp,out)
        else:
            hard01.run_config=capture
            out.mkdir(parents=True,exist_ok=True)
            hard01.execute(temp,out,{})
if __name__=='__main__':main(sys.argv[1],Path(sys.argv[2]))
