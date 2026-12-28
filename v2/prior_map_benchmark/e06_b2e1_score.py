"""Same-binary cold vs causal prefix initial-gyro-bias paired score (no alignment)."""
import json,re,sys
from pathlib import Path
import numpy as np
from e06_b2d2c_audit import read,rows,sha,jsonrows,unique_inventory,load_native,interp,error,summarize,valid

def main(method,ev,cold,bias,out):
    assert method in ('S2','S3')
    m=read(ev/'manifest.json')
    assert sha(ev/'reference.csv')==m['reference_sha256']
    native={k:read(d/'receipt.json') for k,d in [('COLD',cold),('BIAS',bias)]}
    prefix={k:read(d/'prefix-bias.json') for k,d in [('COLD',cold),('BIAS',bias)]}
    a,b=native.values();p,q=prefix.values();seed=a['seed_stamp_ns']
    for r,z in [(a,p),(b,q)]:
        assert r['dataset']==z['dataset']==m['dataset'] and r['manifest_sha256']==z['manifest_sha256']==sha(ev/'manifest.json')
        assert r['seed_stamp_ns']==z['seed_stamp_ns']==seed and z['qualified'] and z['last_stamp_ns']<seed
        assert r['complete'] and r.get('reference_access') is False and r.get('map_unchanged',r.get('tiles_unchanged'))
        assert r['counts']==r['expected_counts']
    assert p['profile']=='COLD' and q['profile']=='BIAS' and p['raw_sample_sha256']==q['raw_sample_sha256']
    assert p['causal_prefix_bias_rad_s']==q['causal_prefix_bias_rad_s']
    assert a['native_binary_sha256']==b['native_binary_sha256'] and a['stream_sha256']==b['stream_sha256']
    assert a['counts']==b['counts'] and unique_inventory(rows(cold/'cloud-sends.csv'))==unique_inventory(rows(bias/'cloud-sends.csv'))
    assert sha(cold/'params.yaml')==sha(bias/'params.yaml')
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv') if int(x['stamp_ns'])>seed}
    epochs=sorted(ref)
    errs={};diag={}
    for k,d in [('COLD',cold),('BIAS',bias)]:
        r=native[k];log=(d/'native.log').read_text(errors='replace')
        markers=[l for l in log.splitlines() if 'E06_INIT_GYRO_BIAS_OVERRIDE' in l]
        if k=='COLD':assert not markers
        for line in markers:
            applied=np.array([float(x) for x in line.split(' applied=',1)[1].split()])
            assert applied.shape==(3,) and np.allclose(applied,q['causal_prefix_bias_rad_s'],atol=1e-7,rtol=1e-5)
        if method=='S2':
            tf={}
            for x in jsonrows(d/'tf.jsonl'):
                if x['pose'] is not None and x['frame']=='map' and x['child']=='base_link' and x['stamp_ns']>0:tf.setdefault(x['stamp_ns'],x)
            series=(np.array(sorted(tf),dtype=np.int64),tf,None)
            hypotheses={'lidar':[0,0,0],'imu':[-.011,-.02329,.04412]}
        else:
            series=load_native(d);hypotheses={'nominal_imu':[-.011,-.02329,.04412]}
        diag[k]=dict(initializer_override_events=len(markers),bias_intervention_exercised=bool(markers),
            marker_samples=markers[:3],native_imu_init_messages=[l for l in log.splitlines() if 'imu init done' in l.lower()][:3],
            native_unique=len(series[0]),rss_kib=r.get('rss_hwm_kib'),native_cpu_s=r.get('cpu_s'),receipt_sha256=sha(d/'receipt.json'),smoke_pass=r.get('smoke_pass'))
        for h,lever in hypotheses.items():
            vals={};ext=np.r_[lever,np.eye(3).ravel()]
            for t in epochs:
                pose=interp(t,series,ext)
                if pose is None:continue
                xyz,rot,_,gap=pose;v=np.r_[xyz,rot.as_quat()];assert valid(v)
                e=error(v,ref[t]);x=e['xyz_m'];y=e['angle_deg']
                e['class']='correct' if x<=.15 and y<=2 else ('danger' if x>.30 or y>5 else 'intermediate')
                vals[t]=e
            errs[k+'-'+h]=vals
    comparisons={}
    for h in hypotheses:
        ea,eb=errs['COLD-'+h],errs['BIAS-'+h];common=sorted(set(ea)&set(eb))
        comparisons[h]=dict(common=len(common),cold=summarize(ea,epochs),bias=summarize(eb,epochs),common_cold=summarize(ea,common),common_bias=summarize(eb,common))
    out.parent.mkdir(parents=True,exist_ok=True)
    result=dict(stage='E06-B2-E1',dataset=m['dataset'],method=method,transport_gate=True,expected=len(epochs),prefix=p,intervention_diagnostics=diag,comparisons=comparisons,
        qualification='gyro initial bias-only diagnostic, not a warmed native LIO state; same postseed inputs and seed; native gravity/scale/covariance/registration unchanged; S2 pose hypotheses separate',formal_accuracy=False,promotion=False)
    out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    if method=='S2' and diag['BIAS']['native_imu_init_messages']:assert diag['BIAS']['bias_intervention_exercised']
    if method=='S3' and diag['BIAS']['native_unique']>0:assert diag['BIAS']['bias_intervention_exercised']
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
