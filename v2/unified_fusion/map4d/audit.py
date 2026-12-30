"""Independent immutable archive receipts; H0 health, not trajectory accuracy."""
import collections,csv,json,sys,hashlib
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
read,write,sha=receipt.read,receipt.write,receipt.sha
def verify(out,args):
    out.mkdir(parents=True,exist_ok=True); lock=read(H/'ARTIFACT_LOCK.json'); r={}
    for arg in args:
        n,p=arg.split('=',1);r[n]=receipt.meta(lock[n]);receipt.tree(lock[n],Path(p))
    write(out/'verified-inputs.json',r)
def trajectory(p):
    a=np.loadtxt(p);assert a.ndim==2 and a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    assert np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1))<1e-6
    return a
def stats(a):
    if len(a)==0:return None
    return dict(n=len(a),p50=float(np.median(a)),p95=float(np.quantile(a,.95)),max=float(np.max(a)))
def h0(ds,root,native,out):
    a=root/'arm';d=a/'run';rep=read(a/'H0-report.json');src=read(native/'raw-source.json');p=read(a/'source-plan.json');sm=read(d/'adapter_summary.json')
    assert rep['dataset']==ds and rep['raw_imu_callback_exact'] and rep['lio_pose_callback_exact'] and rep['bag_CDR_exact']
    assert rep['all_absolute_sources_off'] and rep['actual_graph_factors']['GNSS_fixed']==rep['actual_graph_factors']['MapAbsolute']==0
    assert src['imu_count']==p['raw_imu_count'] and src['imu_gaps_over_100ms']==p['raw_gaps_over_100ms']
    assert sha(a/'core.yaml')==rep['core_sha256'] and sha(root/'runtime-before/runtime-binaries.json')==sha(root/'runtime-after/runtime-binaries.json')
    t=trajectory(d/'hf_local.tum');l=trajectory(d/'lio_local.tum');o=trajectory(d/'hf_optimized.tum')
    im=np.loadtxt(d/'imu_received_ns.txt',dtype=np.int64);assert len(im)==p['raw_imu_count'] and np.all(np.diff(im)>0)
    actual_gaps=[[int(im[i]),int(im[i+1])] for i in np.where(np.diff(im)>100_000_000)[0]]
    assert actual_gaps==p['raw_gaps_over_100ms']
    assoc=collections.Counter();buffer=collections.Counter();factor=[]
    with (d/'hf.log').open(errors='replace') as f:
        for line in f:
            if 'HF_E2BR_ASSOC,' in line:
                n,s,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
                assert n=='LioAbsolute' and int(ok)==1 and float(g)==.025 and abs(float(dt))<=.0250001
                assoc[(n,s,k,dt)]+=1
            elif 'HF_DIAG_FACTOR,' in line:
                n,s,st,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
                assert n=='LioAbsolute' and st=='buffered' and abs(float(dt))<=.0250001
                buffer[(n,s,k,dt)]+=1;factor.append(float(s))
    # Native strings for identical factor receipts, no approximate replacement.
    assert assoc==buffer and len(factor)==len(set(factor))==rep['actual_graph_factors']['LioAbsolute']==sm['lio_submitted']
    f=np.array(sorted(factor)); assert np.all(np.diff(f)>0)
    with (d/'optimized_state.csv').open() as fi:
        rr=list(csv.DictReader(fi))
    bias=np.array([[float(x[k]) for k in ('bax','bay','baz','bgx','bgy','bgz')] for x in rr]);cov=np.array([[float(x[k]) for k in ('pose_cov0','pose_cov1','pose_cov2','pose_cov3','pose_cov4','pose_cov5','vel_cov0','vel_cov1','vel_cov2')] for x in rr])
    ot=np.array([float(x['timestamp']) for x in rr]);assert len(ot)>1 and np.isfinite(bias).all() and np.isfinite(cov).all() and (cov>=0).all()
    dt=np.diff(t[:,0]);step=np.linalg.norm(np.diff(t[:,1:4],axis=0),axis=1);lo=t[:-1,0];hi=t[1:,0];normal=dt<=.1;recover=np.zeros(len(dt),bool);gaprows=[]
    for aa,bb in actual_gaps:
        x,y=aa/1e9,bb/1e9;cross=(lo<y)&(hi>x);post=(hi>=y)&(hi<=y+5);recover|=post|cross
        ix=np.flatnonzero(cross);assert len(ix)>0
        prev=f[f<x];nxt=f[f>=y];assert len(prev) and len(nxt)
        gaprows.append(dict(raw_gap_s=(bb-aa)/1e9,source_start_ns=aa,source_end_ns=bb,overlapping_hf_intervals=int(cross.sum()),
            max_output_gap_s=float(dt[cross].max()),crossing_step_m_max=float(step[cross].max()),postgap_5s_step_m=stats(step[post&~cross]),
            first_factor_after_gap_s=float(nxt[0]-y),first_optimized_state_after_gap_s=float(ot[ot>=y].min()-y) if (ot>=y).any() else None,
            resumed_output_after_gap_s=float(t[t[:,0]>=y,0].min()-y)))
    top=[dict(source_offset_s=float(lo[i]-t[0,0]),dt_s=float(dt[i]),step_m=float(step[i]),near_natural_gap=bool(recover[i])) for i in np.argsort(step)[-10:][::-1]]
    report=dict(stage='Map-4-H1',dataset=ds,actual_factor_receipt_exact=True,optimized_states=len(rr),optimized_trajectory_samples=len(o),
        finite_bias_and_nonnegative_covariance_diagonals=True,accelerometer_bias_norm=stats(np.linalg.norm(bias[:,:3],axis=1)),gyro_bias_norm=stats(np.linalg.norm(bias[:,3:],axis=1)),
        pose_covariance_diagonal_max=float(cov[:,:6].max()),normal_interval_step_m=stats(step[normal]),normal_excluding_gap_recovery_step_m=stats(step[normal&~recover]),
        hf_interval_s=stats(dt),gap_windows=gaprows,largest_steps=top,raw_acceleration_norm_quantiles=src['acceleration_norm_raw_quantiles'],
        raw_first_1s_norm_quantiles=src['first_1s_raw_norm_quantiles'],raw_acceleration_g_hypothesis_only=True,physical_calibration_certified=False,
        formal_accuracy=False,promotion=False,gnss_map_off=True)
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='verify':verify(Path(a[0]),a[1:])
    elif mode=='h0':h0(a[0],*map(Path,a[1:]))
