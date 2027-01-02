"""Frozen common score vs per-arm early reference alignment, diagnostic only."""
import sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5ak'));import score as sc
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
def lock(n,p):
 q=R.read(H/'INPUT_LOCK.json')[n];R.meta(q);R.tree(q,p)
def run(seq,base,raw,prior,reference,out):
 out.mkdir(parents=True,exist_ok=True);cap=seq=='ugv_transition01'
 lock('map5AK-FPV2-'+seq+'-H',base);lock('map5AS-FPV2-ugv_transition01-G-cap10' if cap else 'map5AK-FPV2-'+seq+'-G-raw',raw);lock('map5AM-FPV2-'+seq+'-paired-score',prior);lock('map5AHR1-FPV2-'+seq+'-gnss-contract',reference)
 r=R.read(prior/'report.json');a=np.array(r['H_to_reference_R']);b=np.array(r['H_to_reference_t']);f=r['alignment_first_ns'];cut=f+r['train_duration_s']*10**9
 ref=reference/'official-reference.tum';assert R.sha(ref)==R.read(reference/'report.json')['reference_receipt']['sha256']
 z=sc.track(ref);h=sc.track(base/'arm/run/hf_local.tum');g=sc.track(raw/'arm/run/hf_local.tum')
 assert all(R.read(base/'arm/input.json')[k]==R.read(raw/'arm/input.json')[k] for k in ('/livox/imu','/lio/odom'))
 train=[];test=[]
 for t in range(((f+10**9-1)//10**9)*10**9,min(int(g[0][-1]),int(z[0][-1]),int(h[0][-1]))+1,10**9):
  x=sc.interp(g,t,200000000);y=sc.interp(z,t,250000000);q=sc.interp(h,t,200000000)
  if x is not None and y is not None and q is not None:(train if t<cut else test).append((x[0],y[0],q[0]))
 assert len(train)>=10 and len(test)>=100
 ga,gb=sc.yawfit(np.array([x[0] for x in train]),np.array([x[1] for x in train]));x=np.array([x[0] for x in test]);y=np.array([x[1] for x in test]);q=np.array([x[2] for x in test])
 rr=R.read(raw/'arm/report.json');result=dict(stage='completed',sequence=seq,arm='G-cap10' if cap else 'G-raw',train_epochs=len(train),heldout_epochs=len(test),original_H_alignment_metric=sc.metric(x@a.T+b-y),arm_specific_early_fit_diagnostic=sc.metric(x@ga.T+gb-y),yaw_difference_deg=float(Rotation.from_matrix(ga@a.T).as_euler('xyz',degrees=True)[2]),mean_H_G_displacement=sc.metric(x-q),heading_lock=rr['heading_alignment'].splitlines()[0],not_rankable_new_alignment=True,reference_not_used_for_replay=True,formal_accuracy=False,promotion=False)
 R.write(out/'report.json',result);print(json.dumps(result),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
