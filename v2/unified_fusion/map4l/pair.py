"""Compare same exact raw input controls, no alignment to reference trajectory."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def traj(p):
    a=np.loadtxt(p);assert a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0);return a
def main(full,warm,m,out):
    a,b,c=[p/'arm' for p in (full,warm,m)];I='/livox/imu';L='/lio/odom'
    assert sha(a/'shared-tape.json')==sha(b/'shared-tape.json')==sha(c/'shared-tape.json')
    q=read(a/'input.json');r=read(b/'input.json');s=read(c/'bag-input.json');assert q[I]==r[I]==s[I] and r[L]==s[L]
    for p in (full,warm,m):
        assert read(p/'runtime-before/runtime-binaries.json')==read(p/'runtime-after/runtime-binaries.json')
    assert read(full/'runtime-before/runtime-binaries.json')==read(warm/'runtime-before/runtime-binaries.json')==read(m/'runtime-before/runtime-binaries.json')
    assert sha(a/'run/imu_received_ns.txt')==sha(b/'run/imu_received_ns.txt')==sha(c/'run/imu_received_ns.txt')
    assert np.array_equal(traj(b/'run/lio_local.tum'),traj(c/'run/lio_local.tum'))
    H=read(b/'H-report.json');M=read(c/'G-report.json');F=read(a/'H-report.json')
    assert H['actual_buffered']==M['lio_factors'] and M['map_factors']>0 and H['strict_association_gate_pass']
    def delta(x,y):
        t,u=traj(x/'run/hf_local.tum'),traj(y/'run/hf_local.tum');z,ix,iy=np.intersect1d(t[:,0],u[:,0],return_indices=True)
        assert len(z)>1000
        d=np.linalg.norm(t[ix,1:4]-u[iy,1:4],axis=1)
        return dict(exact_common_output_epochs=len(z),position_difference_rms_m=float(np.sqrt(np.mean(d*d))),position_difference_max_m=float(d.max()))
    out.mkdir(parents=True,exist_ok=True);report=dict(stage='Map-4L-D07-pair',same_IMU_CDR=True,same_warmup_M_LIO_CDR=True,actual_callbacks_exact=True,
      full_startup_rejected=F['association_rejected'],warmup_startup_rejected=H['association_rejected'],warmup_LIO_factors=H['actual_buffered'],M_LIO_factors=M['lio_factors'],M_map_factors=M['map_factors'],
      full_vs_warmup=delta(a,b),warmup_vs_M=delta(b,c),GNSS_factors=0,diagnostic_reference_seed=True,formal_accuracy=False,promotion=False)
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(report)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
