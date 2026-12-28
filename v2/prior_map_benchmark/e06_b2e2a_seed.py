"""Opt-in one-shot perturbation of the admitted map->LiDAR seed only.
No reference, trajectory, sensor or map modification. Unset preserves the previous path.
"""
import copy,hashlib,json,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

PROFILES={'EXACT':(0.,0.),'TX05':(.5,0.),'TX20':(2.,0.),'YAW10':(0.,10.),'YAW30':(0.,30.)}

def apply_pose(pose,profile):
    p=np.asarray(pose,dtype=float)
    assert p.shape==(7,) and np.isfinite(p).all() and abs(np.linalg.norm(p[3:])-1)<.01
    dx,dyaw=PROFILES[profile]
    if not (dx or dyaw):return p.tolist()
    q=p[3:] if dyaw==0 else (Rotation.from_euler('z',dyaw,degrees=True)*Rotation.from_quat(p[3:])).as_quat()
    return [float(p[0]+dx),float(p[1]),float(p[2]),*q.tolist()]

def maybe_seed(seed,source,out):
    profile=os.environ.get('E06_SEED_PROFILE','')
    if not profile:return seed,None
    assert profile in PROFILES and seed['dataset']=='D04' and seed['frame']=='map' and seed['base_frame']=='livox_frame'
    raw=source.read_bytes();assert json.loads(raw)==seed
    p=copy.deepcopy(seed);p['pose_xyzw']=apply_pose(seed['pose_xyzw'],profile)
    (out/'source-seed.json').write_bytes(raw)
    receipt=dict(stage='E06-B2-E2-A',profile=profile,source_seed_sha256=hashlib.sha256(raw).hexdigest(),
                 seed_stamp_ns=seed['stamp_ns'],seed_bag_ns=seed['bag_ns'],base_pose_xyzw=seed['pose_xyzw'],
                 applied_pose_xyzw=p['pose_xyzw'],map_translation_m=[PROFILES[profile][0],0.,0.],
                 map_yaw_deg=PROFILES[profile][1],policy='fixed +map-X translation and/or left rotation about map Z at fixed LiDAR origin; seed-only, no retiming',formal_accuracy=False,promotion=False)
    (out/'seed-intervention.json').write_text(json.dumps(receipt,indent=2)+'\n')
    return p,receipt
