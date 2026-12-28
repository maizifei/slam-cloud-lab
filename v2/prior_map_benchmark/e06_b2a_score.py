"""Paired diagnostics only. Compare native IMU-rate poses at frozen reference epochs.
MAP scored in absolute map coordinates; LIO-only uses a single initial common gauge.
"""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from prepare import read
from e06_tape import sha

def load_native(path):
    rows=[json.loads(line) for line in (path/'imu-odom.jsonl').read_text().splitlines()]
    first={}
    for x in rows:
        if x['pose'] is not None and x['frame']=='world' and x['stamp_ns']>0:
            first.setdefault(x['stamp_ns'],x)
    keys=np.array(sorted(first),dtype=np.int64)
    return keys,first,dict(outputs=len(rows),unique=len(first),nonincreasing=sum(a['stamp_ns']>=b['stamp_ns'] for a,b in zip(rows,rows[1:])))

def interp(t,series,ext):
    ts,rows,_=series
    i=int(np.searchsorted(ts,t))
    if i<len(ts) and ts[i]==t:
        a=rows[t];p=np.array(a['pose']);recv=a['recv_mono_ns'];gap=0
    elif i==0 or i==len(ts) or int(ts[i]-ts[i-1])>20_000_000:return None
    else:
        lo,hi=map(int,ts[i-1:i+1]);a,b=rows[lo],rows[hi];gap=hi-lo;w=(t-lo)/gap
        p0,p1=np.array(a['pose']),np.array(b['pose'])
        r=Slerp([0.,1.],Rotation.from_quat([p0[3:],p1[3:]]))([w]).as_quat()[0]
        p=np.r_[(1-w)*p0[:3]+w*p1[:3],r];recv=max(a['recv_mono_ns'],b['recv_mono_ns'])
    r=Rotation.from_quat(p[3:]);return (p[:3]+r.apply(ext[:3]),r*Rotation.from_matrix(ext[3:].reshape(3,3)),recv,gap)

def metrics(errors,n):
    if not errors:return dict(matches=0,denominator=n)
    d=np.array(errors);good=(d[:,0]<=.15)&(d[:,1]<=2);danger=(d[:,0]>.30)|(d[:,1]>5)
    return dict(matches=len(d),denominator=n,coverage=len(d)/n if n else None,rmse_m=float(np.sqrt(np.mean(d[:,0]**2))),p50_p95_p99_m=np.percentile(d[:,0],[50,95,99]).tolist(),angle_p50_p95_deg=np.percentile(d[:,1],[50,95]).tolist(),correct=int(good.sum()),danger=int(danger.sum()),correct_rate_expected=float(good.sum()/n) if n else None,timely_correct=int((good & (d[:,2]<=250)).sum()),source_age_ms_p50_p95_p99=np.percentile(d[:,2],[50,95,99]).tolist())

def main(lio,mp,ev,out):
    import yaml
    a,b=read(lio/'receipt.json'),read(mp/'receipt.json');m=read(ev/'manifest.json')
    assert a['dataset']==b['dataset']==m['dataset'] and a['mode']=='LIO' and b['mode']=='MAP'
    assert a['manifest_sha256']==b['manifest_sha256']==sha(ev/'manifest.json')
    assert sha(ev/'reference.csv')==m['reference_sha256']
    pa=yaml.safe_load((lio/'params.yaml').read_text())['/**']['ros__parameters'];pb=yaml.safe_load((mp/'params.yaml').read_text())['/**']['ros__parameters']
    ext=np.array(pa['lio.extrinsic.lidar_imu']);assert np.array_equal(ext,pb['lio.extrinsic.lidar_imu'])
    aa,bb=load_native(lio),load_native(mp)
    cut=a['seed_stamp_ns'];assert cut==b['seed_stamp_ns']
    valid={}
    with (ev/'reference.csv').open() as f:
        for r in csv.DictReader(f):
            t=int(r['stamp_ns'])
            if t>=cut:valid[t]=np.array([float(r[k]) for k in ['x','y','z','qx','qy','qz','qw']])
    av={t:q for t in valid if (q:=interp(t,aa,ext)) is not None}
    bv={t:q for t in valid if (q:=interp(t,bb,ext)) is not None}
    common=sorted(av.keys() & bv.keys())
    def err(t,q,receipt,align=None):
        p,r,recv,_=q;g=valid[t]
        if align is not None:
            rot,trans=align;p=rot.apply(p)+trans;r=rot*r
        return [np.linalg.norm(p-g[:3]),np.degrees((Rotation.from_quat(g[3:]).inv()*r).magnitude()),(recv-receipt['schedule_mono_ns']-(t-receipt['first_bag_ns']))/1e6]
    me=[err(t,q,b) for t,q in bv.items()]
    anchor=None;le=[];lm=[];mm=[]
    if common:
        anchor=common[0];g=valid[anchor];p,r,_,_=av[anchor];rot=Rotation.from_quat(g[3:])*r.inv();trans=g[:3]-rot.apply(p)
        le=[err(t,q,a,(rot,trans)) for t,q in av.items() if t>=anchor]
        lm=[err(t,av[t],a,(rot,trans)) for t in common];mm=[err(t,bv[t],b) for t in common]
    transport=a['complete'] and b['complete'] and a.get('map_access') is False and b.get('map_unchanged') and a['stream_sha256']==b['stream_sha256'] and a['counts']==b['counts'] and a['counts']==a['expected_counts']==b['expected_counts']
    result=dict(stage='E06-B2-A-S3-pair-score',dataset=m['dataset'],formal_accuracy=False,promotion=False,transport_gate=bool(transport),native_pair_smoke=bool(a.get('smoke_pass') and b.get('smoke_pass')),expected_reference=len(valid),common_reference=len(common),anchor_stamp_ns=anchor,association='native high-rate /lio/imu/odom, first duplicate retained, Slerp <=20ms bracket, no extrapolation; T_world_imu*T_imu_lidar',lio_only_single_anchor=metrics(le,sum(t>=anchor for t in valid) if anchor else len(valid)),map_absolute=metrics(me,len(valid)),paired_common_lio_aligned=metrics(lm,len(common)),paired_common_map_absolute=metrics(mm,len(common)),lio_output=aa[2],map_output=bb[2],lio_native_receipt_sha256=sha(lio/'receipt.json'),map_native_receipt_sha256=sha(mp/'receipt.json'),nominal_extrinsics_only=True)
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n');print(result)
    assert transport and result['native_pair_smoke'] and common,'pair not qualified; evidence retained'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
