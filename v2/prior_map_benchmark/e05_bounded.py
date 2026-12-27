"""Paired E05-A bounded recovery; wrong-anchor diagnostic is separate from blind global localization."""
from pathlib import Path
import csv,json,sys,math,os,time,subprocess
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import HERE,read,digest,pose
S=read(HERE/'e05-request.json')
def verify_fixture(ds,root):
    f=root/'fixture';ref=root/'reference/reference.json'
    l=read(f/'lock.json');r=read(ref);h=S['locks'][ds]
    assert l['dataset']==ds and digest(f/'lock.json')==h['fixture'] and digest(ref)==h['reference']
    assert digest(f/'map.pcd')==l['map_sha256']
    assert len(l['frames'])==len(r)==32 and [a['rank'] for a in l['frames']]==list(range(32))
    for a in l['frames']:
        assert digest(f/a['scan'])==a['sha256'] and a['ns'] in r
    return f,l,r
def err(x,y):
    D=np.linalg.inv(pose(y))@pose(x)
    return float(np.linalg.norm(D[:3,3])),float(np.degrees(R.from_matrix(D[:3,:3]).magnitude()))
def seed(ref,rank,level,variant):
    # A balanced, non-axis-aligned 6-DoF perturbation with two opposed directions.
    theta=(rank%8)*math.pi/4+math.pi/8+variant*math.pi
    sign=1 if (rank//8+variant)%2==0 else -1
    dp=np.array([level['xy_m']*math.cos(theta),level['xy_m']*math.sin(theta),sign*level['z_m']])
    dr=[sign*level['roll_deg'],(-1 if rank%2 else 1)*sign*level['pitch_deg'],sign*level['yaw_deg']]
    q=(R.from_euler('xyz',dr,degrees=True)*R.from_quat(ref[3:])).as_quat()
    return np.r_[np.array(ref[:3])+dp,q].tolist()
def tasks(lock,ref):
    frames=lock['frames'];assert len(frames)==32
    for f in frames:
        t=f['ns'];rank=f['rank'];r=ref[t]
        yield f,'zero','zero',r,S['zero_bound']
        for level in S['levels']:
            for k in range(S['directions']):
                yield f,level['id']+'_'+str(k),'bounded',seed(r,rank,level,k),[level['bound_m'],level['bound_deg']]
        j=(rank+S['kidnap']['delta_rank'])%len(frames)
        yield f,'wrong_anchor','wrong_anchor',ref[frames[j]['ns']],None
def bit(v):return int(bool(v))
def main(ds,mode,root,binary,out):
    assert ds in S['datasets'] and mode in S['modes'] and digest(binary)==S['binary_sha256']
    assert os.environ.get('OMP_NUM_THREADS')=='1'
    f,l,ref=verify_fixture(ds,root)
    todo={};lines=[]
    for frame,c,scope,s,bound in tasks(l,ref):
        key=(c,frame['ns']);assert key not in todo
        todo[key]=(frame,scope,s,bound)
        lines.append(' '.join([c,frame['ns'],str((f/frame['scan']).resolve())]+[format(v,'.17g') for v in s]))
    assert len(todo)==256
    out.mkdir(parents=True,exist_ok=True)
    started=time.monotonic()
    proc=subprocess.run(['taskset','-c',str(min(os.sched_getaffinity(0))),str(binary),mode,str(f/'map.pcd')],
        input='\n'.join(lines)+'\n',text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=1800)
    if proc.returncode!=0:raise RuntimeError('native failure '+str(proc.returncode)+': '+proc.stderr[-2000:])
    rr=[row.split() for row in proc.stderr.splitlines() if row.startswith('RECEIPT ')]
    assert len(rr)==1
    _,mm,count,target_n,setup,rss=rr[0];assert mm==mode and int(count)==256
    data=[]
    for row,line in zip(csv.DictReader(proc.stdout.splitlines()),lines):
        key=(row['case_id'],row['ns']);assert list(key)==line.split()[:2] and key in todo
        f0,scope,s,bound=todo.pop(key)
        assert all(math.isfinite(float(v)) for k,v in row.items() if k!='case_id')
        x=[float(row[k]) for k in 'x y z qx qy qz qw'.split()]
        e,a=err(x,ref[key[1]]);se,sa=err(s,ref[key[1]])
        shift,angle=float(row['shift_m']),float(row['angle_deg'])
        q=bit(int(row['finite']) and int(row['converged']) and float(row['overlap'])>=.45 and 0<=float(row['rmse_m'])<=.30)
        g=bit(int(row['planes'])>=100 and float(row['ratio'])>=.001)
        strict=bit(q and g and shift<=2 and angle<=15)
        assert strict==int(row['accepted'])
        # Bounds belong to the declared external seed uncertainty class, never selected from pose error.
        recovery=bit(q and g and shift<=bound[0] and angle<=bound[1]) if bound is not None else None
        good=bit(e<=S['thresholds']['good_xyz_m'] and a<=S['thresholds']['good_angle_deg'])
        bad=bit(e>S['thresholds']['danger_xyz_m'] or a>S['thresholds']['danger_angle_deg'])
        age=float(row['wall_ms'])+S['release_ms']
        d=dict(case=key[0],ns=key[1],rank=f0['rank'],split=f0['split'],scope=scope,initial_xyz_m=se,initial_angle_deg=sa,error_xyz_m=e,error_angle_deg=a,
            finite=int(row['finite']),converged=int(row['converged']),quality=q,geometry=g,strict=strict,bounded_accept=recovery,
            solver_good=bit(int(row['finite']) and int(row['converged']) and good),good=good,bad=bad,strict_correct=bit(strict and good),strict_danger=bit(strict and bad),
            bounded_correct=bit(recovery and good) if bound is not None else None,bounded_danger=bit(recovery and bad) if bound is not None else None,
            kidnap_eligible=bit(se>=S['kidnap']['eligible_translation_m'] or sa>=S['kidnap']['eligible_angle_deg']) if scope=='wrong_anchor' else None,
            wall_ms=float(row['wall_ms']),cpu_ms=float(row['cpu_ms']),age_ms=age,fit_ms=float(row['fit_ms']),gate_ms=float(row['gate_ms']),
            coarse_attempt=int(row['coarse_attempt']),coarse_ok=int(row['coarse_ok']),fine_attempt=int(row['fine_attempt']),coarse_ms=float(row['coarse_ms']),
            overlap=float(row['overlap']),rmse_m=float(row['rmse_m']),planes=int(row['planes']),ratio=float(row['ratio']),shift_m=shift,correction_angle_deg=angle)
        for budget in S['budget_ms']:
            d['strict_correct_'+str(budget)]=bit(strict and good and age<=budget)
            d['strict_danger_'+str(budget)]=bit(strict and bad and age<=budget)
            d['bounded_correct_'+str(budget)]=bit(recovery and good and age<=budget) if bound is not None else None
            d['bounded_danger_'+str(budget)]=bit(recovery and bad and age<=budget) if bound is not None else None
        data.append(d)
    assert not todo and len(data)==256
    csvpath=out/'bounded.csv'
    with csvpath.open('w') as fp:
        w=csv.DictWriter(fp,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
    rec=dict(stage='E05-A-bounded',dataset=ds,mode=mode,rows=len(data),binary_sha256=digest(binary),fixture_sha256=S['locks'][ds]['fixture'],
        reference_sha256=S['locks'][ds]['reference'],request_sha256=digest(HERE/'e05-request.json'),csv_sha256=digest(csvpath),
        target_points=int(target_n),setup_ms=float(setup),rss_peak_kib=int(rss),run_s=time.monotonic()-started,warning_lines=len(proc.stderr.splitlines())-1,
        runner=os.environ.get('ImageVersion'),revision=os.environ.get('GITHUB_SHA'),cpu_model=next(x.split(':',1)[1].strip() for x in Path('/proc/cpuinfo').read_text().splitlines() if x.startswith('model name')),
        promotion=False,formal_accuracy=False,complete=True)
    (out/'receipt.json').write_text(json.dumps(rec,indent=2)+'\n')
    for case in dict.fromkeys(r['case'] for r in data):
        rr=[r for r in data if r['case']==case]
        print(ds,mode,case,len(rr),'strict',sum(r['strict_correct'] for r in rr),'solver good',sum(r['solver_good'] for r in rr),'bounded good/bad',sum(r['bounded_correct'] or 0 for r in rr),sum(r['bounded_danger'] or 0 for r in rr),flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
