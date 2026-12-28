"""Evaluator-only timestamp matching; no SE(3) alignment or seed-as-output."""
import csv,json,sys
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2d_geometry import sha,write

def csvs(p):
    with p.open() as f:return list(csv.DictReader(f))
def main(ev,run,out):
    out.mkdir(exist_ok=True)
    m=json.loads((ev/'manifest.json').read_text());r=json.loads((run/'receipt.json').read_text())
    assert r['source_manifest_sha256']==sha(ev/'manifest.json') and m['dataset']==r['dataset']
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in csvs(ev/'reference.csv')}
    expected={int(x['stamp_ns']):int(x['bag_ns']) for x in csvs(ev/'clouds.csv') if int(x['stamp_ns'])>=r['seed_stamp_ns']}
    eligible=set(ref)&set(expected)
    actual={int(x['stamp_ns']):int(x['bag_ns']) for x in csvs(run/'cloud-inventory.csv')}
    assert sha(run/'cloud-inventory.csv')==r['cloud_inventory_sha256'] and expected==actual
    ts=np.array(sorted(actual),dtype=np.int64);taken={};unmatched=duplicate=badrows=seedrows=0;gaps=[]
    native=run/'native-tum.txt'
    if native.exists():
        assert sha(native)==r['native_tum_sha256']
        for line in native.read_text().splitlines():
            if not line.strip() or line.lstrip().startswith('#'):continue
            f=line.split()
            if len(f)!=8:badrows+=1;continue
            t=int(Decimal(f[0])*Decimal(1000000000));p=np.array(list(map(float,f[1:])))
            if not np.isfinite(p).all() or abs(np.linalg.norm(p[3:])-1)>.01:badrows+=1;continue
            i=int(np.searchsorted(ts,t));nearest=min((j for j in (i-1,i) if 0<=j<len(ts)),key=lambda j:abs(int(ts[j])-t))
            q=int(ts[nearest]);gap=abs(q-t)
            if gap>1_000_000:unmatched+=1;continue
            if q==r['seed_stamp_ns']:seedrows+=1;continue
            if q in taken:duplicate+=1;continue
            taken[q]=p;gaps.append(gap)
    errors=[];angles=[];good=bad=0
    for t in sorted(eligible&set(taken)):
        x,y=taken[t],ref[t];d=float(np.linalg.norm(x[:3]-y[:3]));a=float(np.degrees((Rotation.from_quat(y[3:]).inv()*Rotation.from_quat(x[3:])).magnitude()))
        errors.append(d);angles.append(a);good+=int(d<=.15 and a<=2);bad+=int(d>.30 or a>5)
    result=dict(dataset=r['dataset'],method='MOLA point-to-point',formal_accuracy=False,promotion=False,
      complete=r['complete'],full_denominator=len(eligible),matched=len(errors),correct=good,danger=bad,
      missing_expected=len(eligible)-len(errors),seed_epoch_excluded_from_outputs=True,seed_rows=seedrows,
      duplicate=duplicate,unmatched=unmatched,invalid=badrows,association_tolerance_ns=1_000_000,
      max_association_gap_ns=max(gaps,default=None),rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
      p95_m=float(np.percentile(errors,95)) if errors else None,angle_p95_deg=float(np.percentile(angles,95)) if angles else None,
      qualification='native TUM registered pose, nominal lidar center, no alignment, offline not realtime; timestamp/pose semantics still diagnostic')
    write(out/'result.json',result)
    assert r['complete'] and len(errors)>0,'native score unavailable'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
