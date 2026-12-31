"""No reference, no absolute initial pose: exact D04 package causal integrity."""
import sys,json,hashlib,collections as C
from pathlib import Path
import numpy as np
def sha(p):return hashlib.file_digest(p.open('rb'),'sha256').hexdigest()
def main(root,out):
    p=root/'input';m=json.loads((p/'manifest.json').read_text())
    for k in ('no_initial_pose','reference_trajectory_absent','absolute_seed_absent','only_relative_earlier_LIO'):assert m[k]
    assert m['query_count']==len(m['queries'])==21 and not m['formal_accuracy'] and not m['promotion']
    assert sha(p/'map.pcd')==m['map_sha256']
    fs={'manifest.json','map.pcd'};counts=C.Counter();qids=set()
    for q in m['queries']:
        assert set(q)=={'query_id','kind','source_ns','release_ns','single_scan','causal_three_scan_available','scans'}
        assert q['query_id'] not in qids;qids.add(q['query_id']);counts[q['kind']]+=1
        assert q['causal_three_scan_available'] and len(q['scans'])==3
        ts=[]
        for s in q['scans']:
            assert set(s)=={'source_ns','release_ns','cloud','sha256','point_count','T_current_imu_from_scan_imu'}
            assert s['source_ns']<=q['source_ns'] and s['source_ns']<=s['release_ns']<=q['release_ns']
            assert s['cloud']==f"clouds/{s['source_ns']}.xyz";f=p/s['cloud'];fs.add(s['cloud'])
            assert sha(f)==s['sha256'] and f.stat().st_size==s['point_count']*12 and s['point_count']>0
            assert np.isfinite(np.fromfile(f,dtype='<f4')).all()
            T=np.asarray(s['T_current_imu_from_scan_imu']);R=T[:3,:3]
            assert T.shape==(4,4) and np.isfinite(T).all() and np.allclose(T[3],[0,0,0,1],atol=1e-8)
            assert np.allclose(R.T@R,np.eye(3),atol=1e-7) and abs(np.linalg.det(R)-1)<1e-7
            ts.append(s['source_ns'])
        s=q['scans'][-1]
        assert ts[0]<ts[1]<ts[2]==q['source_ns'] and s['release_ns']==q['release_ns'] and s['cloud']==q['single_scan'] and np.allclose(s['T_current_imu_from_scan_imu'],np.eye(4),atol=1e-7)
    assert set(x.relative_to(p).as_posix() for x in p.rglob('*') if x.is_file())==fs
    assert sorted(counts.values())==[2,19],counts
    out.mkdir(parents=True,exist_ok=True);(out/'report.json').write_text(json.dumps(dict(stage='Map-4R-D04-GLoc-input-integrity',queries=len(qids),kinds=counts,unique_clouds=len(fs)-2,verified_relative_matrices=63,verified_map_sha256=m['map_sha256'],all_causal=True,reference_absent=True,absolute_seed_absent=True,not_relocalization_result=True,formal_accuracy=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
