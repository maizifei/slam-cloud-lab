"""Post-live same-runner evaluator; never accessible to seed/online match worker.
Test the optimized deferred streaming path vs original unmodified C1 batch.
"""
import argparse,csv,json,math,subprocess,time,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
from c0a_prepare import read,write,require,digest
HERE=pathlib.Path(__file__).resolve().parent
def run(cmd,out,stdin=None):
    start=time.monotonic()
    with out.open('w') as f:
        subprocess.run(cmd,input=stdin,text=True,stdout=f,check=True,timeout=150)
    return time.monotonic()-start
def load(p):return list(csv.DictReader(p.open()))
def diff(a,b,keys):
    return math.dist([float(a[k]) for k in keys],[float(b[k]) for k in keys])
def angle(a,b,keys):
    return math.degrees((Rotation.from_quat([float(a[k]) for k in keys]).inv()*Rotation.from_quat([float(b[k]) for k in keys])).magnitude())
def main():
    p=argparse.ArgumentParser()
    for k in ('root','out','original','stream'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();r=a.root;d=a.out/'regression';d.mkdir(mode=0o700);seed=r/'private/approved-seed.txt';packets=r/'input/packets';mapfile=r/'input/map.pcd';manifest=(packets/'packets.txt').read_text();prefix=seed.read_text()
    require(len(manifest.splitlines())==59 and len(prefix.split())==6,'regression source')
    base=d/'original.csv';fast=d/'optimized.csv';one=d/'single.csv'
    sec=run([str(a.original),str(mapfile),str(packets),str(seed),'gravity',str(base)],d/'original.log')
    cmd=[str(a.stream),str(mapfile),str(packets),'-','gravity_stream','-']
    speed=run(cmd,fast,prefix+manifest)
    run(cmd,one,prefix+manifest.splitlines()[0]+'\n')
    b=load(base);f=load(fast);o=load(one);require(len(b)==len(f)==59 and len(o)==1,'stream batch/single count')
    require(o[0]['stamp_ns']==f[0]['stamp_ns'] and all(o[0][k]==f[0][k] for k in f[0] if k!='fit_ms'),'short-stream identical first result')
    fields=('stamp_ns','accepted','reason','points','window_scans','registration_points','ndt_converged','plane_count','candidate_valid','pre_geometry_accept','observation_valid')
    errors=[];metricmax={k:0. for k in ('overlap','rmse_m','shift_m','angle_deg','plane_ratio','eig0','eig1','eig2','eig3','eig4','eig5')};status_error=[]
    for x,y in zip(b,f):
        for k in fields:
            if x[k]!=y[k]:status_error.append(dict(stamp_ns=x['stamp_ns'],field=k,original=x[k],fast=y[k]))
        values={}
        for pre in ('','map_odom_','state_'):
            values[pre+'position_m']=diff(x,y,[pre+k for k in ('x','y','z')])
            values[pre+'angle_deg']=angle(x,y,[pre+k for k in ('qx','qy','qz','qw')])
        errors.append(values)
        for k in metricmax:metricmax[k]=max(metricmax[k],abs(float(x[k])-float(y[k])))
    maxima={k:max(v[k] for v in errors) for k in errors[0]};same_pose=all(v<= (.001 if k.endswith('_m') else .01) for k,v in maxima.items())
    req=read(HERE/'a2c0b3live-request.json');priorpath=HERE/'c0b3b2-l-startup.json';require(digest(priorpath.read_bytes())==req['failed_l_evidence']['startup_sha256'],'failed L startup evidence SHA');prior=read(priorpath);currentpath=a.out/'clean/yaw-search.json'
    # Full same-runner original search; never consumed by live startup. Compare
    # exact candidate offsets, supports, rank, source hashes and gate. For the
    # clipped mean only allow 1e-12 absolute FP rounding (historical vs current).
    q=read(currentpath) if currentpath.exists() else None
    original_search=d/'original-startup';original_search.mkdir(mode=0o700)
    run(['python3',str(HERE/'yaw_search.py'),'--map',str(mapfile),'--packets',str(r/'input/startup'),'--seed',str(r/'input/prior.txt'),'--out',str(original_search)],d/'original-startup.log')
    oq=read(original_search/'yaw-search.json')
    def compare(a,b):
        if b is None:return False
        def equal(x,y):
            if isinstance(x,dict):
                return isinstance(y,dict) and x.keys()==y.keys() and all(abs(x[k]-y[k])<=1e-12 if k=='clipped_mean_distance' else equal(x[k],y[k]) for k in x if k!='wall_s')
            if isinstance(x,list):return isinstance(y,list) and len(x)==len(y) and all(equal(v,w) for v,w in zip(x,y))
            return x==y
        return equal(a,b)
    same_search=compare(prior,q) and compare(oq,q)
    fit=lambda z:dict(p95_ms=float(np.percentile([float(x['fit_ms']) for x in z],95)),max_ms=max(float(x['fit_ms']) for x in z))
    receipt=dict(experiment_id=req['experiment_id'],baseline_rows=len(b),stream_rows=len(f),single_stream_rows=len(o),status_errors=status_error,pose_max_delta=maxima,metric_max_delta=metricmax,original_wall_s=sec,optimized_wall_s=speed,original_fit=fit(b),optimized_fit=fit(f),matcher_regression_pass=bool(not status_error and same_pose),live_search_receipt_available=q is not None,search_comparison_status="compared" if q is not None else "not_run",same_search_scores_and_rank=same_search,original_search_vs_historical_pass=compare(prior,oq),same_runner_original_search_wall_s=oq['wall_s'],historical_search_score_rank_pass=compare(prior,q),same_runner_search_score_rank_pass=compare(oq,q),clipped_mean_rounding_tolerance=1e-12,previous_search_wall_s=prior['wall_s'],current_search_wall_s=q['wall_s'] if q else None,regression_pass=not status_error and same_pose and same_search,promotion=False)
    write(a.out/'optimization-regression.json',receipt);print(json.dumps(receipt),flush=True)
    require(receipt['regression_pass'],'optimization regression failed; no acceptance')
if __name__=='__main__':main()
