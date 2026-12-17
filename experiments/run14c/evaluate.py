#!/usr/bin/env python3
"""Independent post-replay checkpoint evaluation, no query-derived transform."""
import pathlib,sys,json,csv,re,yaml
import numpy as np
from calibrate import rot
O=pathlib.Path("evidence/run14c");data=pathlib.Path("data/eval")
t=np.loadtxt(O/'localization_imu.tum',ndmin=2)
conv=json.loads(pathlib.Path('evidence/run13e1/construction_seq2/conversion.json').read_text())
n=conv['written']['/livox/lidar']
assert t.shape[1]==8 and np.isfinite(t).all() and len(t)>1
assert np.all(np.diff(t[:,0])>0)
fit=json.loads((O/'map_enu_calibration.json').read_text())
R=np.array(fit['R_enu_map']);v=np.array(fit['t_enu_map_m']);yaw=np.deg2rad(fit['yaw_deg'])
q=t[:,4:8];base=np.array(yaml.safe_load(open('config/rtk_slam/experiment.yaml'))['frames']['t_imu_base_m'])
p=(t[:,1:4]+rot(q,base))@R.T+v
a=np.array([0.,0.,np.sin(yaw/2),np.cos(yaw/2)])
qout=np.column_stack((a[3]*q[:,:3]+q[:,3:4]*a[:3]+np.cross(a[:3],q[:,:3]),a[3]*q[:,3]-q[:,:3]@a[:3]))
np.savetxt(O/'traj_online.txt',np.column_stack((t[:,0],p,qout)),fmt='%.9f')
(O/'enu_origin.json').write_text(json.dumps(fit['origin_llh'])+'\n')
sys.path.insert(0,str(data/'eval'))
from readers import read_ground_truth
from coords import convert_extracted_points_to_utm
from metrics import se3_errors
gt=read_ground_truth(str(data/'ground_truth/construction_seq2.csv'))
rows=[];assoc=[]
for g in gt:
    i=int(np.argmin(abs(t[:,0]-g['timestamp'])));dt=float(t[i,0]-g['timestamp'])
    if abs(dt)>.20:continue
    u=convert_extracted_points_to_utm([{'position':p[i].copy()}],fit['origin_llh'])[0]
    e=u['position']-g['position']
    rows.append(dict(point_id=g['id'],environment=g['env'],timestamp=g['timestamp'],dt_s=dt,dx_m=float(e[0]),dy_m=float(e[1]),dz_m=float(e[2]),error_xy_m=float(np.linalg.norm(e[:2])),error_3d_m=float(np.linalg.norm(e))))
    assoc.append({'extracted_point':u,'gt_point':g})
def stats(rows):
    if not rows:return {'count':0}
    return {'count':len(rows),'rmse_3d_m':float(np.sqrt(np.mean([r['error_3d_m']**2 for r in rows]))),'rmse_xy_m':float(np.sqrt(np.mean([r['error_xy_m']**2 for r in rows]))),'rmse_z_m':float(np.sqrt(np.mean([r['dz_m']**2 for r in rows]))),'max_3d_m':max(r['error_3d_m'] for r in rows)}
log=(O/'localization.log').read_text(errors='replace'); scores=[float(s) for s in re.findall(r'Global ICP Converged Succeed! FitnessScore: ([0-9.eE+-]+)',log)]
gap=float(np.max(np.diff(t[:,0])));lastdiff=float(t[-1,0]-conv['terminal_empty_audit']['last_valid_lidar_s'])
res={'trajectory_count':len(t),'converted_lidar_count':n,'coverage':len(t)/n,'trajectory_first_s':float(t[0,0]),'trajectory_last_s':float(t[-1,0]),'max_gap_s':gap,'last_lidar_dt_s':lastdiff,'trajectory_length_m':float(np.linalg.norm(np.diff(t[:,1:4],axis=0),axis=1).sum()),'init_success_count':len(scores),'init_fitness_scores':scores,'init_failure_count':log.count('Global ICP Converged Fail'),'total_checkpoints':len(gt),'matched':len(rows),'absolute_fixed_map_transform':stats(rows),'per_environment':{env:stats([r for r in rows if r['environment']==env]) for env in sorted(set(g['env'] for g in gt))},'secondary_query_se3_aligned_diagnostic':se3_errors(assoc),'query_gt_used_for_estimation':False,'map_calibration_train_rmse_3d_m':fit['train_rmse_3d_m']}
res['operational_pass']=len(t)>=.97*n and gap<2 and abs(lastdiff)<1 and len(scores)==1 and len(rows)==len(gt)
(O/'metrics.json').write_text(json.dumps(res,indent=2)+'\n');print(json.dumps(res,indent=2))
if rows:
    with (O/'checkpoint_errors.csv').open('w') as f:
        wr=csv.DictWriter(f,fieldnames=list(rows[0]));wr.writeheader();wr.writerows(rows)
assert res['operational_pass'],"Localization coverage/initialization/checkpoint gate failed; inspect evidence"
