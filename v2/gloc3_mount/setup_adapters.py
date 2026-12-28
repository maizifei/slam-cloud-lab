"""Create runtime copies (separate workflow, no prior workflow file modifications).
Documented minimal fork of G1 adapters for nominal mounting, exact same native
algorithms, checkpoint and refinement thresholds.
"""
from pathlib import Path as P
import shutil,json,hashlib
here=P(__file__).resolve().parent;src=here.parent/'gloc3'
for name in ['geometry.py','refine.py']:
    shutil.copyfile(src/name,here/name)
p=(src/'native.py').read_text().replace('G1_causal_gravity_no_position_yaw_or_query_reference','M0_nominal_mount_no_measured_gravity_no_position_yaw_or_query_reference').replace("roll_pitch_deg=[0,0],information='measured_gravity_fixed_coarse_4DOF'","roll_pitch_deg=[-30,30],information='nominal_mount_only_bounded_roll_pitch'").replace("dof='4DOF_gravity_fixed'","dof='SE3_bounded_nominal_mount'").replace("'status':'gravity_unavailable'","'status':'mount_unavailable'").replace('gravity-assisted G1 track','M0 nominal-mount diagnostic').replace('raw_sensor_axes_','nominal_mount_axes_')
(here/'native.py').write_text(p)
p=(src/'bbs_gravity.cpp').read_text();a='Eigen::Vector3d(0,0,-M_PI),Eigen::Vector3d(0,0,M_PI)';assert a in p
(here/'bbs_gravity.cpp').write_text(p.replace(a,'Eigen::Vector3d(-M_PI/6,-M_PI/6,-M_PI),Eigen::Vector3d(M_PI/6,M_PI/6,M_PI)'))
p=(src/'run_native.sh').read_text();a='for dataset in jeplo koide-outdoor koide-indoor; do';assert a in p
(here/'run_native.sh').write_text(p.replace(a,'for dataset in jeplo; do'))
p=(src/'assess.py').read_text().replace("for mode in ['jeplo','koide-outdoor','koide-indoor']:","for mode in ['jeplo']:").replace('gravity_valid','mount_available').replace('gravity_angle','mount_angle_not_measured').replace('gravity_reason','mount_reason').replace('reference_labeled_diagnostic','M0_nominal_mount_reference_labeled_diagnostic')
(here/'assess.py').write_text(p)
print(json.dumps({x:hashlib.sha256((here/x).read_bytes()).hexdigest() for x in ['geometry.py','refine.py','native.py','bbs_gravity.cpp','run_native.sh','assess.py']},indent=2))
