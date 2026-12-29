"""Reference-free, local point-to-plane matcher candidate. No HF feedback."""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'map1c2b'))
import source as g

def estimate(m,points,seed):
    # Same deterministic 0.25 m source voxel, robust plane and rank model as B1.
    x=g.ds(points);T=seed.copy();last=None
    try:
        for i in range(10):
            keep,J,r=m.rows(x,T)
            if not g.good(J):return None,dict(reason='rank',iterations=i,n=int(keep.sum()))
            w=np.minimum(1.,.1/np.maximum(abs(r),1e-12))
            d=-np.linalg.solve(J.T@(w[:,None]*J),J.T@(w*r))
            if not np.isfinite(d).all():return None,dict(reason='nonfinite')
            T=g.delta(T,d);last=d
            if np.linalg.norm(d)<1e-6:break
        keep,J,r=m.rows(x,T)
        if not g.good(J):return None,dict(reason='rank_final',n=int(keep.sum()))
        # Re-evaluate final gradient; a max iteration exit is not convergence.
        w=np.minimum(1.,.1/np.maximum(abs(r),1e-12))
        d=-np.linalg.solve(J.T@(w[:,None]*J),J.T@(w*r))
    except (ValueError,np.linalg.LinAlgError):
        return None,dict(reason='solver_error')
    stats=dict(iterations=i+1,n=int(keep.sum()),fraction=float(keep.mean()),
        plane_rms_m=float(np.sqrt(np.mean(r*r))),scaled_information_eigenvalues=g.eig(J).tolist(),
        correction_m=float(np.linalg.norm(T[:3,3]-seed[:3,3])),
        correction_rad=float(Rotation.from_matrix(seed[:3,:3].T@T[:3,:3]).magnitude()),
        final_step_m=float(np.linalg.norm(d[3:])),final_step_rad=float(np.linalg.norm(d[:3])))
    reason='accepted'
    if stats['fraction']<.4:reason='support'
    elif stats['plane_rms_m']>.15:reason='residual'
    elif stats['correction_m']>.5 or stats['correction_rad']>np.deg2rad(10):reason='seed_disagreement'
    elif stats['final_step_m']>.02 or stats['final_step_rad']>.02:reason='not_converged'
    return (T if reason=='accepted' else None),dict(reason=reason,**stats)

def selftest():
    assert g.selftest()['planar_rank_rejected']
    # Empty correspondence negative: cannot emit a confident pose.
    class Empty:
        def rows(self,x,T):return np.zeros(len(x),bool),np.empty((0,6)),np.empty(0)
    assert estimate(Empty(),np.random.default_rng(1).normal(size=(200,3)),np.eye(4))[0] is None

def local(root):
    import json,time,collections
    root=Path(root);base=Path(__file__).resolve().parent.parent
    plan=json.loads((base/'map1c3b2/LOCAL_PLAN.json').read_text())
    boot=json.loads((base/'map1c2b/B1_CI_REPORT.json').read_text());A=np.array(boot['T_map_recorded_lio'])
    poses={int(t):[float(y) for y in v] for t,*v in (x.split() for x in (root/'source/local.txt').read_text().splitlines())}
    m=g.Map(root/'full/map.pcd');q=json.loads((root/'query/jobs.json').read_text())
    rows=[]
    for j in q['jobs']:
        t=int(j['source_ns']);r=int(j['release_ns'])
        if t<=plan['approval_ns'] or r>plan['end_imu_ns']-500_000_000:continue
        x=g.scan(root/'query/scans'/j['scan']);v=np.array(poses[t]);v[3:]/=np.linalg.norm(v[3:])
        start=time.monotonic();T,s=estimate(m,x,A@g.pose(v));s['compute_ms']=(time.monotonic()-start)*1000
        s['stamp_ns']=t;s['scan']=j['scan'];rows.append(s)
    print(collections.Counter(x['reason'] for x in rows),len(rows),np.percentile([x['compute_ms'] for x in rows],[50,95,100]),flush=True)
    return rows
if __name__=='__main__':
    selftest()
    if len(sys.argv)>1:
        import json
        out=local(sys.argv[1]);Path(sys.argv[2]).write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
