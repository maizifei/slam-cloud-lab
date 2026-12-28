"""Independent matched scoring for native S1 standalone and causal frozen-LIO TF."""
import json,sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from prepare import read
from e06_tape import sha
from e06_b1_r1_score import main as base_score,jsonrows,csvrows
def main(ev,base,external,out):
    out.mkdir(parents=True,exist_ok=True)
    a,b=read(base/'receipt.json'),read(external/'receipt.json')
    assert a['dataset']==b['dataset'] and a['method']==b['method']
    assert a['manifest_sha256']==b['manifest_sha256']==sha(ev/'manifest.json')
    assert a['map_sha256']==b['map_sha256'] and a['seed_sha256']==b['seed_sha256'] and a['binary_sha256']==b['binary_sha256']
    assert not a['external_odom'] and b['external_odom']
    pa=yaml.safe_load((base/'params.yaml').read_text())['/**']['ros__parameters']
    pb=yaml.safe_load((external/'params.yaml').read_text())['/**']['ros__parameters']
    delta={k for k in set(pa)|set(pb) if pa.get(k)!=pb.get(k)}
    assert delta<={'map_path','publish_tf','enable_map_odom_tf','use_odom_tf_prediction','odom_frame_id','level_map_to_odom','level_map_to_odom_tf_only'},delta
    results={}
    for label,folder in [('standalone',base),('external',external)]:
        dst=out/(label+'.json')
        try:base_score(ev,folder,dst)
        except AssertionError:
            if not dst.exists():raise
        r=read(dst)
        if label=='external':
            r['qualification']='causal frozen pre-roll S3 LIO TF seeds (ZOH <=100ms), same source/one seed, native gyro-only deskew unchanged; no new measurement at query time'
            r['native_odom_seed_attempts']=b.get('native_odom_seed_attempts',0)
            dst.write_text(json.dumps(r,indent=2)+'\n')
        results[label]=r
    def inventory(folder):
        return [(int(x['stamp_ns']),int(x['bag_ns']),x['seed_admitted']) for x in csvrows(folder/'cloud-sends.csv')]
    paired=inventory(base)==inventory(external)
    refs={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in csvrows(ev/'reference.csv')}
    eligible={t for t,_,flag in inventory(external) if flag=='1'} & set(refs)
    def poses(folder):
        p={}
        for x in jsonrows(folder/'poses.jsonl'):
            if not x['seed_ack_phase'] and x['frame']=='map' and x['stamp_ns'] in eligible:p.setdefault(x['stamp_ns'],np.asarray(x['pose']))
        return p
    aa,bb=poses(base),poses(external);common=sorted(aa.keys()&bb.keys())
    def errors(pp):
        if not common:return {'matches':0}
        d=np.array([np.linalg.norm(pp[t][:3]-refs[t][:3]) for t in common])
        ang=np.array([np.degrees((Rotation.from_quat(refs[t][3:]).inv()*Rotation.from_quat(pp[t][3:])).magnitude()) for t in common])
        return dict(matches=len(common),rmse_m=float(np.sqrt(np.mean(d**2))),p95_m=float(np.percentile(d,95)),angle_p95_deg=float(np.percentile(ang,95)),correct=int(((d<=.15)&(ang<=2)).sum()),danger=int(((d>.30)|(ang>5)).sum()))
    transport=bool(paired and a['complete'] and b['complete'] and b['map_unchanged'] and b['seed_anchor_tf'] and b['tf_emitted']==b['odom_expected']==b['odom_available'] and b.get('native_odom_seed_attempts',0)>0)
    result=dict(stage='E06-B2-C-S1-pair',dataset=a['dataset'],method=a['method'],formal_accuracy=False,promotion=False,transport_gate=transport,identical_cloud_inventory=paired,parameter_delta=sorted(delta),common_reference=len(common),denominator=len(eligible),common_standalone=errors(aa),common_external=errors(bb),standalone=results['standalone'],external=results['external'],native_seed_sources=b.get('registration_seed_sources',{}),causal_prediction_age_ms=b.get('odom_age_ms_p50_p95_p99_max'),native_receipt_sha256=sha(external/'receipt.json'),historical_comparator='B1-R1 same binary, input, params except native TF prediction wiring; separate Actions runners, not same-hardware resource benchmark')
    (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(result)
    assert transport,'native external seed or matched transport not qualified; retain evidence'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
