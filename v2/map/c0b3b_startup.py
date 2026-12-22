"""Actual measured search/approval runtime on five isolated packets.
Evaluate motion using only captured local poses and original IMU after approval.
No HF initialized; no future packets exposed to the search process.
"""
import argparse,csv,json,math,subprocess,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from startup_guard import approve
from native import digest,read,write,require
HERE=Path(__file__).resolve().parent
def motion(local,imu,through,r):
    states=[]
    for l in local.read_text().splitlines():
        ns,*pose=l.split();states.append((int(ns),np.array(list(map(float,pose)))))
    subset=[v for n,v in states if n<=through];require(len(subset)>=5,'local startup coverage')
    pos=np.array([v[:3] for v in subset]);q=Rotation.from_quat(np.array([v[3:] for v in subset]))
    displacement=np.max(np.linalg.norm(pos-pos[0],axis=1));angle=np.max((q[0].inv()*q).magnitude())*180/math.pi
    samples=[]
    with imu.open() as f:
        for x in csv.DictReader(f):
            if int(x['header_ns'])<=through:samples.append(x)
    require(samples,'IMU coverage')
    # Original column names must be retained, not inferred from row order.
    a=np.array([[float(x[k]) for k in ('ax_mps2','ay_mps2','az_mps2')] for x in samples])
    g=np.array([[float(x[k]) for k in ('gx_radps','gy_radps','gz_radps')] for x in samples])
    gyro=float(np.median(np.linalg.norm(g,axis=1)));std=float(np.std(np.linalg.norm(a,axis=1)))
    coverage=through<=states[-1][0]
    limit=displacement<=r['startup_static_displacement_m'] and angle<=r['startup_static_rotation_deg'] and gyro<=r['startup_static_gyro_median_radps'] and std<=r['startup_static_acc_norm_std_mps2']
    return dict(local_samples=len(subset),imu_samples=len(samples),local_coverage_through_approval=coverage,max_displacement_m=float(displacement),max_rotation_deg=float(angle),gyro_median_radps=gyro,acc_norm_std_mps2=std,static_motion_screen_pass=bool(coverage and limit),latest_local_stamp_ns=str(max(n for n,v in states if n<=through)))
def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    root=a.root;out=a.out;r=read(HERE/'a2c0b3b-request.json');c=read(HERE/'a2c0a-request.json');y=read(HERE/'a2b2b-request.json');pub=root/'input';priv=root/'private';result=root/'startup-results'
    stamps=[int(x.split()[1]) for x in (pub/'startup/packets.txt').read_text().splitlines()]
    require(len(stamps)==5,'startup packet count')
    cmd=['sudo','-u','map-seed','--','env','-i','HOME=/home/map-seed','PATH=/usr/bin:/bin','OPENBLAS_NUM_THREADS=1','/usr/bin/python3',str(root/'code/v2/map/yaw_search.py'),'--map',str(pub/'map.pcd'),'--packets',str(pub/'startup'),'--seed',str(pub/'prior.txt'),'--out',str(result)]
    begin=time.monotonic_ns()
    with (out/'startup-worker.log').open('w') as f:subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=300)
    search_done=time.monotonic_ns()
    receipt=approve(result,pub/'map.pcd',pub/'startup',pub/'prior.txt',y)
    finish=time.monotonic_ns()
    q=read(result/'yaw-search.json');require(receipt['approved'] and receipt['approved_seed_sha256']==c['startup_seed_sha256']==digest(priv/'approved-seed.txt'),'startup seed regression')
    # Source-time availability lower bound assumes fifth input already delivered when search starts.
    availability=stamps[-1]+finish-begin
    m=motion(priv/'local.txt',priv/'imu.csv',availability,r)
    early=motion(priv/'local.txt',priv/'imu.csv',stamps[-1]+50000000,r)
    qual=dict(experiment_id=r['experiment_id'],job='startup',diagnostic_complete=True,search_approval_pass=True,startup_stamps_ns=[str(x) for x in stamps],first_to_fifth_input_s=(stamps[-1]-stamps[0])/1e9,worker_wall_s=(search_done-begin)/1e9,search_internal_wall_s=q['wall_s'],approval_wall_s=(finish-begin)/1e9,first_input_to_approval_lower_bound_s=(availability-stamps[0])/1e9,approval_source_time_lower_bound_ns=str(availability),search_candidates=q['candidates_evaluated'],support=q['best']['support_0p5'],distinct_margin=q['distinct_margin'],seed_sha256=receipt['approved_seed_sha256'],early_assumed_50ms_motion=early,actual_latency_motion=m,live_static_init_eligible=m['static_motion_screen_pass'],approval_is_lower_bound_not_actual_ros_delivery=True,hf_launched=False,gnss_enabled=False,promotion=False)
    write(out/'qualification.json',qual)
    write(out/'yaw-search.json',q);write(out/'startup-approval.json',receipt)
    print(json.dumps(qual),flush=True)
if __name__=='__main__':main()
