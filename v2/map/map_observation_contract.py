"""Experimental offline observation contract; deliberately no HF delivery.
T_prior_map_imu comes from the accepted matcher candidate at the atomic LIO state stamp.
"""
import math,re,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'runner'))
import numpy as np
from native import require

KEYS=('x','y','z','qx','qy','qz','qw')
def canonical_stamp(value):
    require(type(value) is str and re.fullmatch(r'[1-9][0-9]{0,18}',value) is not None,'timestamp is not canonical integer-ns string')
    i=int(value);require(0<i<=2**63-1,'int64 range')
    return i

def record(row,stamp,source_sha,manifest,spec):
    require(canonical_stamp(row['stamp_ns'])==stamp,'state/measurement timestamp mismatch')
    require(manifest['map_frame']==spec['map_frame'] and manifest['pose_child_frame']==spec['child_frame'],'map product frame mismatch')
    accepted=row['accepted']=='1';require(row['observation_valid']==row['accepted'],'observation validity mismatch')
    measurement=None
    if accepted:
        require(row['candidate_valid']=='1' and row['pre_geometry_accept']=='1' and row['reason']=='accepted' and source_sha is not None,'invalid accepted observation')
        p=[float(row[k]) for k in KEYS];require(all(map(math.isfinite,p)) and abs(math.sqrt(sum(x*x for x in p[3:]))-1)<.002,'invalid candidate pose')
        measurement=dict(position_m=p[:3],orientation_xyzw=p[3:],covariance_6x6=None)
    spectrum=[float(row['eig'+str(i)]) for i in range(6)]
    require(all(math.isfinite(v) and v>=0 for v in spectrum) and spectrum==sorted(spectrum),'invalid geometry spectrum')
    r=dict(schema_version=spec['schema_version'],stamp_ns=str(stamp),clock_domain=spec['clock_domain'],map_id=manifest['map_id'],
      map_sha256=manifest['map_sha256'],parent_frame=spec['map_frame'],child_frame=spec['child_frame'],source_cloud_sha256=source_sha,
      observation_valid=accepted,reason=row['reason'],measurement=measurement,covariance_status='unqualified',
      fusion_eligible=False,quality=dict(overlap=float(row['overlap']),rmse_m=float(row['rmse_m']) if float(row['rmse_m'])>=0 else None,
        plane_count=int(row['plane_count']),scaled_geometry_eigenvalues=spectrum,plane_ratio=float(row['plane_ratio']),
        geometry_scope='normalized point-to-plane information surrogate; rotation lever scale 10m; not covariance'))
    validate(r,spec);return r

def validate(r,spec):
    canonical_stamp(r['stamp_ns'])
    require(r['schema_version']==spec['schema_version'] and r['clock_domain']==spec['clock_domain'] and r['parent_frame']==spec['map_frame'] and r['child_frame']==spec['child_frame'],'wrong observation frame/clock/schema')
    require(type(r['observation_valid']) is bool and r['fusion_eligible'] is False and r['covariance_status']=='unqualified','unqualified measurement must not reach HF')
    require(re.fullmatch(r'[a-f0-9]{64}',r['map_sha256']) is not None and bool(r['map_id']),'invalid map identity')
    h=r['source_cloud_sha256'];require(h is None or re.fullmatch(r'[a-f0-9]{64}',h) is not None,'invalid cloud identity')
    m=r['measurement']
    if r['observation_valid']:
        require(h is not None and r['reason']=='accepted' and isinstance(m,dict) and set(m)=={'position_m','orientation_xyzw','covariance_6x6'} and m['covariance_6x6'] is None,'accepted record contract')
        a=m['position_m'];q=m['orientation_xyzw'];require(len(a)==3 and len(q)==4 and all(math.isfinite(float(x)) for x in [*a,*q]) and abs(np.linalg.norm(q)-1)<.002,'invalid measurement')
    else:require(m is None and r['reason']!='accepted','rejected record carries pose')
    require(0<=r['quality']['overlap']<=1 and 0<=r['quality']['plane_ratio']<=1 and r['quality']['plane_count']>=0,'invalid quality')
