import json,pathlib,math,hashlib
import numpy as np
from scipy.spatial.transform import Rotation
from reference_audit import exact_ns
P=pathlib.Path
lock=json.loads(P('v2/data/fpv2/c6-extrinsics-lock.json').read_text())
out=P('f2a1');out.mkdir(exist_ok=True)
summary={}
for qpath in P('gnss').rglob('qualification.json'):
    q=json.loads(qpath.read_text());seq=q['sequence'];assert q['discovery_pass']
    matches=[d for d in (P('lio')/seq).rglob('qualification.json') if json.loads(d.read_text()).get('sequence')==seq and (d.parent/'max_end/trajectory.tum').is_file()]
    assert len(matches)==1
    assert json.loads(matches[0].read_text())['arms']['max_end']['runtime_pass']
    t=np.array([exact_ns(l.split()[0]) for l in (matches[0].parent/'max_end/trajectory.tum').read_text().splitlines() if l.strip() and not l.startswith('#')],dtype=np.int64)
    assert np.all(np.diff(t)>0)
    summary[seq]={}
    for side in ('left','right'):
        rows=json.loads((qpath.parent/(side+'-fixed-candidate.json')).read_text())
        assert all(r['quality']==6 and r['association_clock']=='record' for r in rows)
        assert all(b['stamp_ns']>a['stamp_ns'] for a,b in zip(rows,rows[1:]))
        accepted=[];rejected=[]
        for r in rows:
            C=np.array(r['covariance'],dtype=float).reshape(3,3)
            if not np.isfinite(C).all() or not np.allclose(C,C.T,atol=1e-10) or np.min(np.linalg.eigvalsh(C))<=0:
                rejected.append(r['stamp_ns']);continue
            accepted.append(dict(stamp_ns=r['stamp_ns'],latitude_deg=r['latitude'],longitude_deg=r['longitude'],altitude_m=r['altitude'],covariance_enu_m2=C.tolist(),sigma_enu_m=np.sqrt(np.diag(C)).tolist(),quality='fixed',quality_record_ns=r['quality_record_ns']))
        # No alignment to future LIO or reference. Keep raw GNSS timestamps.
        path=out/(seq+'-'+side+'.json')
        path.write_text(json.dumps(accepted,indent=2))
        short=[r for r in accepted if t[0]<=r['stamp_ns']<=t[0]+120000000000]
        summary[seq][side]=dict(input=len(rows),accepted=len(accepted),rejected_covariance=len(rejected),first_120s=len(short),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),first_stamp_ns=accepted[0]['stamp_ns'] if accepted else None,last_stamp_ns=accepted[-1]['stamp_ns'] if accepted else None,origin_policy='first causally admitted fix; no reference',lever_candidate_m=lock['gnss_candidate'][side],lever_frame_verified=False)
assert set(summary)=={'ugv_parking03','ugv_transition00'}
assert summary['ugv_transition00']['right']['first_120s']>0
report=dict(sequences=summary,scope='GNSS transport candidate only; no HF runtime or physical calibration',covariance_policy='finite symmetric positive definite ENU covariance; no tuning; preserve full covariance and diagonal sigma separately',quality_clock='bag record association, not hardware sync',hf_pose_frame_verified=False,formal_admission=False)
(out/'qualification.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report))
