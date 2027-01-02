"""Explain G-H errors by predeclared post-GNSS rigid-motion diagnostic.
Do not score against independently refitted truth or modify estimator."""
import sys,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5uv'));import audit_pair as a
def lock(n,r,f):a.lock(n,r,U/f)
def analyze(h,g,corrected,w,out):
    out.mkdir(parents=True,exist_ok=True)
    for k,x in [('H',h),('G-native',g)]:lock('map5R-FPV2-'+k+'-HF-control',x,'map5st/INPUT_LOCK.json')
    lock('map5Z-FPV2-clock-lever-xy-floor1-HF-G-control',corrected,'map5ac/INPUT_LOCK.json')
    lock('map5W-FPV2-five-arm-reference-diagnostic',w,'map5xyz/INPUT_LOCK.json')
    report=a.read(w/'report.json');end=report['GNSS_end_s']
    Ht=a.track(h/'arm/run/hf_local.tum');t=Ht[:,0];j=int(np.searchsorted(t,end));train=(t>=end)&(t<end+30);test=t>=end+30
    assert train.sum()>300 and test.sum()>1000
    arms={}
    for name,root in [('native',g),('clock_lever_floor1',corrected)]:
        G=a.track(root/'arm/run/hf_local.tum');assert np.array_equal(t,G[:,0])
        x=Ht[:,1:3];y=G[:,1:3];e=G[:,1:4]-Ht[:,1:4]
        A=x[train]-x[train].mean(0);B=y[train]-y[train].mean(0)
        theta=math.atan2(float(np.sum(A[:,0]*B[:,1]-A[:,1]*B[:,0])),float(np.sum(A*B)))
        rot=Rotation.from_euler('z',theta).as_matrix()[:2,:2];tr=y[train].mean(0)-rot@x[train].mean(0)
        f=x@rot.T+tr-y
        Rg=Rotation.from_quat(G[:,4:]).as_matrix();Rh=Rotation.from_quat(Ht[:,4:]).as_matrix()
        angles=Rotation.from_matrix(Rg@np.transpose(Rh,(0,2,1))).as_euler('xyz',degrees=True)
        arms[name]=dict(H_G_displacement_at_GNSS_end_m=e[j].tolist(),H_G_displacement_last_m=e[-1].tolist(),H_G_orientation_delta_end_deg=angles[j].tolist(),H_G_orientation_delta_post_median_deg=np.median(angles[t>=end],axis=0).tolist(),H_G_orientation_delta_last_deg=angles[-1].tolist(),post_outage_rigid_diagnostic_theta_deg=math.degrees(theta),post_outage_rigid_translation_m=tr.tolist(),same_frame_training_rms_m=float(np.sqrt(np.mean(np.sum(e[train,:2]**2,axis=1)))),same_frame_heldout_rms_m=float(np.sqrt(np.mean(np.sum(e[test,:2]**2,axis=1)))),post_outage_rigid_training_residual_rms_m=float(np.sqrt(np.mean(np.sum(f[train]**2,axis=1)))),post_outage_rigid_heldout_residual_rms_m=float(np.sqrt(np.mean(np.sum(f[test]**2,axis=1)))))
    rep=dict(stage='completed',original_W_boundary_s=end,training_duration_s=30.,training_epochs=int(train.sum()),heldout_epochs=int(test.sum()),arms=arms,diagnostic_H_G_difference_not_accuracy=True,no_change_to_W_score=True,reference_not_used_for_fit=True,formal_accuracy=False,promotion=False)
    a.write(out/'report.json',rep);print(rep,flush=True)
if __name__=='__main__':analyze(*map(Path,sys.argv[1:]))
