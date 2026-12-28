"""Independent startup sensitivity: full clip LIO-only vs restart at fixed seed.
Only evaluator receives reference. Both get one common epoch gauge, no optimized alignment.
"""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from prepare import read
from e06_tape import sha
from e06_b2a_score import load_native,interp,metrics
def main(pre,cold,ev,out):
    a,b,m=read(pre/'receipt.json'),read(cold/'receipt.json'),read(ev/'manifest.json')
    assert a['dataset']==b['dataset']==m['dataset'] and a['manifest_sha256']==b['manifest_sha256']==sha(ev/'manifest.json')
    assert sha(ev/'reference.csv')==m['reference_sha256'] and a['tape_sha256']==b['tape_sha256']
    assert a['native_binary_sha256']==b['native_binary_sha256'] and a['upstream_config_sha256']==b['upstream_config_sha256']
    assert all(not q['map_access'] and not q['seed_access'] and not q['reference_access'] and q['complete'] for q in [a,b])
    import yaml
    def ext(p):return np.asarray(yaml.safe_load((p/'params.yaml').read_text())['/**']['ros__parameters']['lio.extrinsic.lidar_imu'])
    e=ext(pre);assert np.array_equal(e,ext(cold))
    refs={}
    with (ev/'reference.csv').open() as f:
        for r in csv.DictReader(f):
            t=int(r['stamp_ns'])
            if t>=b['seed_stamp_ns']:refs[t]=np.array([float(r[k]) for k in ['x','y','z','qx','qy','qz','qw']])
    ap,bp=load_native(pre),load_native(cold)
    left={t:q for t in refs if (q:=interp(t,ap,e)) is not None}
    right={t:q for t in refs if (q:=interp(t,bp,e)) is not None}
    common=sorted(left.keys()&right.keys());assert common
    anchor=common[0]
    def score(series,receipt):
        p,r,_,_=series[anchor];g=refs[anchor];rot=Rotation.from_quat(g[3:])*r.inv();tr=g[:3]-rot.apply(p)
        err=[]
        for t in common:
            p,r,recv,_=series[t];g=refs[t];p=rot.apply(p)+tr;r=rot*r
            err.append([np.linalg.norm(p-g[:3]),np.degrees((Rotation.from_quat(g[3:]).inv()*r).magnitude()),(recv-receipt['schedule_mono_ns']-(t-receipt['first_bag_ns']))/1e6])
        return metrics(err,len(common))
    result=dict(stage='E06-B2-C-S3-startup-pair',dataset=m['dataset'],formal_accuracy=False,promotion=False,expected_reference=len(refs),pre_roll_matches=len(left),restart_matches=len(right),common_reference=len(common),anchor_stamp_ns=anchor,pre_roll_lio=score(left,a),restart_lio=score(right,b),qualification='same native binary, two startup policies, initial common-epoch SE3 gauge only, local drift sensitivity not absolute map error')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n');print(result)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
