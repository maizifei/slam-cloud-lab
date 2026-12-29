"""R1 cross-arm audit: H2 is the primary no-map control, not historical H-R1."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
IMU='/livox/imu';LIO='/lio/odom'
read=lambda p:json.loads(p.read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def stats(d):
    assert len(d) and np.isfinite(d).all()
    return dict(n=len(d),median=float(np.median(d)),p95=float(np.quantile(d,.95)),max=float(d.max()),rms=float(np.sqrt(np.mean(d*d))))
def comparison(h,tr,first):
    s=(tr[:,0]>=h[0,0])&(tr[:,0]<=h[-1,0]);a=tr[s];t=a[:,0];assert len(t)>10000
    v=np.column_stack([np.interp(t,h[:,0],h[:,k]) for k in (1,2,3)])
    d=np.linalg.norm(a[:,1:4]-v,axis=1)
    return dict(full_xyz_difference_m=stats(d),pre_map_xyz_difference_m=stats(d[t<first]),post_map_xyz_difference_m=stats(d[t>=first]))
def main(root,out):
    root=Path(root);out=Path(out);arms={}
    for k in ('H2','M025','M050'):
        p=root/k/'arm';r=read(p/'m_report.json');q=read(p/'input.json');prov=read(p/'m_provenance.json')
        assert r['passed'] and r['gnss_off'] and prov['shared_receipt_sha256']==sha(p/'shared_receipt.json')
        tr=np.loadtxt(p/'run/hf_local.tum');assert np.isfinite(tr).all() and np.all(np.diff(tr[:,0])>0)
        arms[k]=(p,r,{n:q[n] for n in (IMU,LIO)},prov,tr)
    h=arms['H2'];res={}
    for k,a in arms.items():
        assert a[2]==h[2] and a[3]['shared_receipt_sha256']==h[3]['shared_receipt_sha256']
        if k=='H2':continue
        c=comparison(h[4],a[4],a[1]['first_map_submit_state_s'])
        gates=dict(pre_map_consistency=c['pre_map_xyz_difference_m']['rms']<=.10,material_effect=c['post_map_xyz_difference_m']['max']>.02)
        res[k]=dict(passed=all(gates.values()),checks=gates,relative_to_H2=c,map_factors=a[1]['factors'].get('MapAbsolute',0),events=a[1]['events'])
    report=dict(stage='Map-1-C2-B3-M-R1-paired',passed=all(v['passed'] for v in res.values()),same_raw_sensor_cdr_all_arms=True,shared_receipt_sha256=h[3]['shared_receipt_sha256'],historical_H_raw_cdr_identity_claim=False,prior_H_regression=h[1]['comparison_to_historical_H'],primary_control='H2',arms=res,no_trajectory_alignment=True,gnss_off=True,formal_accuracy_admission=False,promotion=False)
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(out.read_text());assert report['passed'],report['arms']
if __name__=='__main__':main(*sys.argv[1:])
