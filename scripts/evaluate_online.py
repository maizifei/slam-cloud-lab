#!/usr/bin/env python3
"""Compare causal base-center trajectory with official checkpoint coordinates."""
import json,sys,math
from pathlib import Path
import numpy as np
p=Path(sys.argv[1]); ev=Path(sys.argv[2]); seq=sys.argv[3]
sys.path.insert(0,str(ev/'eval'))
from eval import evaluate_trajectory
from readers import read_ground_truth
from metrics import absolute_errors,se3_errors
gt=read_ground_truth(str(ev/'ground_truth'/f'{seq}.csv'))
traj=np.loadtxt(p/'traj_online.txt',ndmin=2)
rows=[{'point_id':g['id'],'timestamp':g['timestamp']} for g in gt if traj[0,0]<=g['timestamp']<=traj[-1,0]]
assocs=evaluate_trajectory(str(p/'traj_online.txt'),rows,{g['id']:g for g in gt},json.loads((p/'enu_origin.json').read_text()))
if not assocs: raise RuntimeError('no causal checkpoint association')
result={'total_checkpoints':len(gt),'matched':len(assocs),'checkpoint_ids':[a['gt_idx'] for a in assocs],
        'trajectory_start':float(traj[0,0]),'trajectory_end':float(traj[-1,0]),'trajectory_samples':len(traj),
        **absolute_errors(assocs),**(se3_errors(assocs) or {})}
(p/'metrics.json').write_text(json.dumps(result,indent=2,default=lambda x:x.tolist() if hasattr(x,'tolist') else float(x)))
print(result)
