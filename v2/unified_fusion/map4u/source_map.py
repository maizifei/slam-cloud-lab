"""Source-only HF+GNSS corrected geometry candidate; not loop-closure SLAM.
GNSS residuals in the source posterior are in-sample; independent survey
partition controls admission. No query data ever read."""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import *
from geom_assets import verify_tape,scan_rows,pcd,voxel,write_pcd,sha
from audit import fixed_frame,tr,to_utm,BASE,ANT
def run(tape,h,g,official,intake,old,out):
    m=verify_tape(tape,'stadtgarten_seq1');meta=read(intake/'report.json');prior=read(old/'report.json')
    assert sha(official)==meta['survey']['official_hashes']['stadtgarten_seq1'] and prior['source_manifest_sha256']==sha(tape/'source-manifest.json')
    a=read(h/'report.json');b=read(g/'report.json');assert a['source_manifest_sha256']==b['source_manifest_sha256']==sha(tape/'source-manifest.json')
    assert all(a['input_fingerprints'][k]==b['input_fingerprints'][k] for k in ('/livox/imu','/lio/odom')) and b['map_factors']==a['map_factors']==0
    out.mkdir(parents=True,exist_ok=True)
    report=dict(stage='Map-4U-source-HF-map-candidate',original_global_admission=False,source_manifest_sha256=sha(tape/'source-manifest.json'),source_control_sha256=sha(official),h_natural_gap=read(h/'natural-gap.json'),g_natural_gap=read(g/'natural-gap.json'),formal_accuracy=False,promotion=False,no_query_data=True,no_loop_closure=True)
    if not b['heading_locked'] or not b['gnss_mechanism_pass']:
        write(out/'report.json',dict(report,disposition='source_GNSS_runtime_not_qualified',candidate_map_built=False));return
    z=fixed_frame(g);t,P=tr(g/'arm/run/hf_local.tum')
    # Build source-only map from actual smoothed+propagated state at packet
    # header stamps. Never extrapolate / bridge a natural IMU outage.
    arr=scan_rows(tape);tt=np.array([x[1] for x in arr],np.int64);ii,x,Q=interp(t,P,tt)
    xs=[];ws=[];raw=0
    for j,k in enumerate(ii):
        p,epoch,_=arr[k];cloud=Q[j].apply(pcd(p))+x[j];raw+=len(cloud);v,w=voxel(cloud,np.ones(len(cloud)),.25);xs.append(v);ws.append(w)
    xyz,w=voxel(np.concatenate(xs),np.concatenate(ws),.25);assert int(w.sum())==raw and len(xyz)>10000
    mp=out/'source_hf_map.pcd';write_pcd(mp,xyz)
    # Native G absolute output parity verified by fixed_frame; source controls
    # never participated in HF run or map build.
    rows=list(csv.DictReader(official.open()));ts=np.array([ns(r['timestamp']) for r in rows],np.int64);j,xx,Q=interp(t,P,ts);xx+=Q.apply(BASE)
    ids=[rows[k]['point_id'] for k in j];y=np.array([[float(rows[k][a]) for a in ('easting','northing','height')] for k in j])
    fitids=meta['survey']['source_fit_ids'];holdids=meta['survey']['source_heldout_ids']
    train=np.array([i for i,k in enumerate(ids) if k in fitids],int);held=np.array([i for i,k in enumerate(ids) if k in holdids],int)
    assert not set(train)&set(held) and len(train)+len(held)==len(ids)
    fitted=fit_metric(xx,y,train,held)
    direct=to_utm(apply(z['T'],xx),z['origin']);directerr=direct-y
    def met(ix):return metric(directerr[ix]) if len(ix) else None
    # Posterior GNSS residuals are correlated with the input; never label
    # them independent heldout accuracy. Report for debugging only.
    gt,v=sidecar(tape/'gnss_sidecar.txt');f=np.flatnonzero(v[:,3]==4);k,gx,R=interp(t,P,gt[f]);f=f[k];gx+=R.apply(ANT);gy=enu(v[f,:3],np.array(z['origin']))
    report.update(disposition='candidate_map_built_no_promotion',candidate_map_built=True,map_sha256=sha(mp),map_points=len(xyz),source_scan_count=len(ii),source_scan_count_total=len(arr),unassociated_scan_ns=[int(tt[k]) for k in sorted(set(range(len(tt)))-set(ii))],raw_points=raw,source_runtime_strict_gate=b['local_mechanism_pass'],native_heading_lock_ns=z['lock_ns'],native_global_export_parity_m=z['parity_m'],survey_fitted_partition=fitted,survey_direct_native=dict(train=met(train),heldout=met(held),all=metric(directerr)),posterior_GNSS_in_sample=metric(apply(z['T'],gx)-gy),original_LIO_survey=prior['survey_UTM'],original_LIO_GNSS=prior['GNSS_ENU'],independent_map_admission=False,gnss_posterior_residual_not_independent=True)
    write(out/'report.json',report)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
