"""Paired same-source/seed map geometry diagnostic, independent consumer."""
import itertools,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'map4b'))
from audit import read,write,lines
def main(ds,root,out):
    cases=['full','balanced-26','normal-priority-26'] if ds=='D03' else ['full','balanced-52','normal-priority-52']
    runs={c:read(root/c/'report.json') for c in cases};b=runs['full']
    assert all(r['dataset']==ds and r['roster_sha256']==b['roster_sha256'] and r['anchor']==b['anchor'] and not r['promotion'] for r in runs.values())
    rows={c:{x['bin']:x for x in lines(root/c/'matching.jsonl')} for c in cases}
    assert all(list(v)==list(rows['full']) for v in rows.values())
    for key in rows['full']:
        a=[rows[c][key] for c in cases]
        assert all(x['stamp_ns']==a[0]['stamp_ns'] and x['input_reason']==a[0]['input_reason'] and x['attempted']==a[0]['attempted'] for x in a)
        if a[0]['attempted']:
            assert all(x['seed_T_map_imu']==a[0]['seed_T_map_imu'] and x['imu_xyz_sha256']==a[0]['imu_xyz_sha256'] for x in a)
    res={}
    for a,c in itertools.combinations(cases,2):
        A=rows[a];B=rows[c];common=[k for k in A if A[k]['status']==B[k]['status']=='accepted'];p=[];ang=[]
        for k in common:
            x=np.array(A[k]['T_map_imu']);y=np.array(B[k]['T_map_imu'])
            p.append(np.linalg.norm(x[:3,3]-y[:3,3]));ang.append(Rotation.from_matrix(x[:3,:3].T@y[:3,:3]).magnitude()*180/np.pi)
        res[a+'__'+c]=dict(common_accepted=len(common),only_a=sum(A[k]['status']=='accepted' and B[k]['status']!='accepted' for k in A),
            only_b=sum(B[k]['status']=='accepted' and A[k]['status']!='accepted' for k in A),
            common_position_difference_rms_m=float(np.sqrt(np.mean(np.square(p)))) if p else None,
            common_rotation_difference_rms_deg=float(np.sqrt(np.mean(np.square(ang)))) if ang else None)
    out.mkdir(parents=True,exist_ok=True);write(out/'comparison.json',dict(stage='Map-4-A3-R1-S',dataset=ds,same_exact_roster_and_seed=True,
        cases={c:{k:r[k] for k in ('attempted','accepted','accepted_fraction_of_attempts','disposition','longest_between_accepted_s','postseed_outage_edge_inclusive_max_s','accepted_fraction_of_postseed_bins','seed_geometry_diagnostic','model')} for c,r in runs.items()},
        paired=res,trajectory_or_truth_accuracy=False,formal_accuracy=False,hf_factor_admission=False,promotion=False))
if __name__=='__main__':main(sys.argv[1],Path(sys.argv[2]),Path(sys.argv[3]))

