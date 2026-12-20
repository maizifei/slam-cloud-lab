"""Evaluation has separate access to private reference; never fits HF output."""
import os,sys,shutil
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from native import read,write,case,digest,require,run
dataset,sequence=sys.argv[1:3]
root=Path.cwd()
out=(root/'evidence/native').resolve()
bundle=(root/'runner-store'/case(dataset,sequence)['contract_key']).resolve()
private=root/'runner-store/eval';private.mkdir(mode=0o700,exist_ok=True)
reference=bundle/'reference';result=out/'C00'
# These reference paths are constructed after the sensor-only replay has exited.
if dataset=='rtk-slam':
    ev=private/'rtk';(ev/'ground_truth').mkdir(parents=True);shutil.copytree(private/'official-code',ev/'eval')
    shutil.copyfile(reference/'control_points.csv',ev/'ground_truth'/f'{sequence}.csv')
    run(sys.executable,root/'scripts/evaluate_online.py',result,ev,sequence)
    m=read(result/'metrics.json')
    require(m['matched']>0,'no matched checkpoints')
    write(out/'evaluation.json',{'scope':'official causal sparse control-point score','dataset':dataset,'sequence':sequence,'metrics':m,'reference_sha256':digest(reference/'control_points.csv')})
else:
    p=private/'msn';p.mkdir();d=p/'msn_data/msn-de-campus/extracted'/sequence
    (d/'GNSS/raw').mkdir(parents=True)
    for src,dst in [('GroundTruth.TXT','GroundTruth.TXT'),('source_calibration.yaml','config.yaml'),('rtklib.pos','GNSS/raw/rtklib.pos')]:shutil.copyfile(reference/src,d/dst)
    b=p/'evidence/run13b';b.mkdir(parents=True)
    shutil.copyfile(bundle/'conversion.json',b/'input_audit.json');(b/'R0').symlink_to(result)
    write(p/'inventory/selection.json',[{'sequence':sequence,'rtk_file':'rtklib.pos'}])
    run(sys.executable,root/'experiments/run13c/evaluate.py',cwd=p,env=dict(os.environ,MSN_SEQUENCE=sequence))
    e=p/'evidence/run13b2';c=read(e/'evaluation.json');ref=c['candidate_ranking'][0]
    require((ref['axis'],ref['point'])==('ENU','antenna'),'reference frame changed')
    a=read(b/'input_audit.json');g=np.loadtxt(e/'groundtruth_utc_raw.tum');g[:,1:4]+=np.asarray(ref['shift'])
    f=np.loadtxt(e/'rtk_enu.csv',delimiter=',',skiprows=1);h=np.loadtxt(result/'traj_online.txt')
    h[:,1:4]+=Rotation.from_quat(h[:,4:8]).apply(np.asarray(a['antenna_in_imu'])-np.asarray(a['base_in_imu']))
    l=np.loadtxt(result/'lio_local.tum')
    require(a['bag_end_utc']-h[-1,0]<2 and a['bag_end_utc']-l[-1,0]<2,'trajectory ends too early')
    lo=max(g[0,0],h[0,0]);hi=min(g[-1,0],h[-1,0])
    t=g[(g[:,0]>=lo)&(g[:,0]<=hi),0];q=f[(f[:,4]==1)&(f[:,0]>=lo)&(f[:,0]<=hi),0]
    def metrics(ts):
        require(len(ts)>100,'insufficient reference overlap')
        delta=np.column_stack([np.interp(ts,h[:,0],h[:,i])-np.interp(ts,g[:,0],g[:,i]) for i in (1,2,3)])
        n=np.linalg.norm(delta,axis=1)
        return dict(n=len(n),rmse_3d=float(np.sqrt(np.mean(n*n))),rmse_xy=float(np.sqrt(np.mean(np.sum(delta[:,:2]**2,axis=1)))),rmse_z=float(np.sqrt(np.mean(delta[:,2]**2))),p95_3d=float(np.percentile(n,95)))
    write(out/'evaluation.json',dict(dataset=dataset,sequence=sequence,scope='Conditional ENU antenna reference; RTK-only translation; not independent ground truth',reference=metrics(t),fixed_reference=metrics(q),reference_rtk_holdout_rmse_m=ref['holdout']['rmse_3d']))
receipt=read(out/'execution-receipt.json');receipt.update(evaluation_pass=True,accuracy_promotion=False);write(out/'execution-receipt.json',receipt)
