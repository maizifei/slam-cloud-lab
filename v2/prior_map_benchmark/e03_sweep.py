"""Paired E03 perturbation sweep. No estimator input other than point clouds and synthetic seed.
The scorer retains raw solver outcome, unchanged E02 acceptance, and prior-only rejection.
"""
from pathlib import Path
from collections import defaultdict
import csv,sys,json,os,subprocess,time,math,hashlib,platform
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import HERE,read,digest,pose
SPEC=read(HERE/'e03-request.json')
AXES={k:SPEC['perturbation'][k] for k in ('xy_m','yaw_deg','z_m','roll_deg','pitch_deg')}
def label(axis,v):
    return axis+'_'+format(v,'.8g').replace('.','p')
def offsets(axis,magnitude,i):
    a=np.pi/4*(i%8);sign=1 if (i%2)==0 else -1
    dp=np.zeros(3);dr=np.zeros(3)
    if axis=='xy_m':dp[:2]=magnitude*np.array([np.cos(a),np.sin(a)])
    elif axis=='z_m':dp[2]=sign*magnitude
    elif axis in ('roll_deg','pitch_deg','yaw_deg'):dr[('roll_deg','pitch_deg','yaw_deg').index(axis)]=sign*magnitude
    elif axis=='joint':
        dp[:2]=magnitude[0]*np.array([np.cos(a),np.sin(a)])
        dr[2]=magnitude[1]*(1 if i//8%2==0 else -1)
    elif axis!='zero':raise ValueError(axis)
    return dp,dr
def seed(ref,axis,v,i):
    dp,dr=offsets(axis,v,i)
    return np.r_[np.array(ref[:3])+dp,(R.from_euler('xyz',dr,degrees=True)*R.from_quat(ref[3:])).as_quat()]
def make_batch(frames,refs,split,cases,fixture):
    lines=[];expect={};selected=[v for v in frames if v['split']==split]
    for i,f in enumerate(selected):
        t=f['ns'];ref=refs[t]
        for name,axis,v in cases:
            s=f['e02_seed'] if axis=='witness' else seed(ref,axis,v,i)
            k=(name,t)
            assert k not in expect
            expect[k]=(f,axis,v,np.asarray(s,dtype=float))
            lines.append(' '.join([name,t,str((fixture/f['scan']).resolve())]+[format(a,'.17g') for a in s]))
    return '\n'.join(lines)+'\n',expect
def accuracy(x,ref):
    q=pose(x);y=pose(ref)
    d=q[:3,3]-y[:3,3];e=R.from_matrix(y[:3,:3].T@q[:3,:3]).magnitude()*180/np.pi
    return float(np.linalg.norm(d[:2])),float(d[2]),float(e)
def collect(binary,fixture,refs,frames,cases,split,mode,out):
    tape,expect=make_batch(frames,refs,split,cases,fixture)
    file=out/(split+'.requests');file.write_text(tape)
    # One process per phase, one resident map, fixed CPU. No per-frame truth or feedback.
    cpu=min(os.sched_getaffinity(0))
    raw=out/(split+'.raw')
    cmd=['taskset','-c',str(cpu),str(binary),mode,str(fixture/'map.pcd')]
    ts=time.monotonic()
    with file.open() as f, raw.open('w') as g:
        p=subprocess.run(cmd,stdin=f,stdout=g,stderr=subprocess.PIPE,text=True,timeout=2100)
    if p.returncode:raise RuntimeError(p.stderr[-2200:])
    logs=[s.split() for s in p.stderr.splitlines() if s.startswith('RECEIPT ')]
    assert len(logs)==1
    _,m,n,nt,setup,rss=logs[0]
    assert m==mode and int(n)==len(expect)
    seen=set();scored=[]
    for r in csv.DictReader(raw.open()):
        key=r['case_id'],r['ns'];assert key in expect and key not in seen;seen.add(key)
        f,axis,v,s=expect[key];ref=refs[f['ns']]
        assert all(math.isfinite(float(x)) for k,x in r.items() if k!='case_id')
        candidate=[float(r[k]) for k in 'x y z qx qy qz qw'.split()]
        xy,z,ang=accuracy(candidate,ref)
        initxy,initz,initang=accuracy(s,ref)
        a=int(r['accepted']);basic=int(r['basic'])
        conv=int(r['converged']);finite=int(r['finite'])
        quality=int(finite and conv and float(r['overlap'])>=.45 and 0<=float(r['rmse_m'])<=.30)
        geometry=int(int(r['planes'])>=100 and float(r['ratio'])>=.001)
        prior=int(float(r['shift_m'])<=2 and float(r['angle_deg'])<=15)
        # Retain exactly the production-candidate E02 gate plus counterfactual decomposition.
        assert basic==quality*prior and a==quality*prior*geometry
        good=int(xy<=.15 and ang<=2)
        bad=int(xy>.30 or ang>5)
        scored.append(dict(case=key[0],ns=key[1],rank=f['rank'],axis=axis,magnitude=json.dumps(v,separators=(',',':')),
            initial_xy_m=initxy,initial_z_m=initz,initial_angle_deg=initang,
            xy_m=xy,z_m=z,angle_deg=ang,finite=finite,converged=conv,quality=quality,geometry=geometry,prior=prior,
            accepted=a,solver_good=finite*conv*good,quality_good=quality*geometry*good,correct=a*good,
            danger=a*bad,good_xyz_angle=int(a and math.hypot(xy,z)<=.15 and ang<=2),
            prior_only_good=int(quality*geometry*good and not prior),wall_ms=float(r['wall_ms']),cpu_ms=float(r['cpu_ms']),
            fit_ms=float(r['fit_ms']),gate_ms=float(r['gate_ms']),it=int(r['it']),coarse_attempt=int(r['coarse_attempt']),
            coarse_ok=int(r['coarse_ok']),coarse_it=int(r['coarse_it']),coarse_ms=float(r['coarse_ms']),
            fine_attempt=int(r['fine_attempt']),planes=int(r['planes']),ratio=float(r['ratio']),overlap=float(r['overlap']),
            rmse_m=float(r['rmse_m']),shift_m=float(r['shift_m']),correction_angle_deg=float(r['angle_deg'])))
    assert seen==set(expect)
    with (out/(split+'.csv')).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(scored[0]));w.writeheader();w.writerows(scored)
    raw.unlink();file.unlink()
    stat=dict(rows=len(scored),target_points=int(nt),setup_ms=float(setup),rss_peak_kib=int(rss),
              cpu=cpu,elapsed_s=time.monotonic()-ts,csv_sha256=digest(out/(split+'.csv')),
              warnings=len(p.stderr.splitlines())-1)
    print(split,mode,stat,flush=True)
    return scored,stat
def grid():
    g=[('zero','zero',0),('e02','witness',0)]
    for axis,values in AXES.items():
        g.extend((label(axis,x),axis,x) for x in values)
    g.extend(('joint_'+str(i+1),'joint',v) for i,v in enumerate(SPEC['perturbation']['joint']))
    return g
def bracket(screen):
    # Choose adjacent levels around the first loss of 80% raw-solver retention among
    # that method's zero-3D-success screen frames. This is a descriptive boundary, no gate tuning.
    def full(r):return int(r['solver_good']) and math.hypot(float(r['xy_m']),float(r['z_m']))<=.15
    zero={r['ns'] for r in screen if r['axis']=='zero' and full(r)}
    result={};cases=[('zero','zero',0)]
    for axis,levels in AXES.items():
        record=dict(zero_good=len(zero),rates=[],interval=None)
        if len(zero)>=4:
            prev=0.
            for level in levels:
                branch=[r for r in screen if r['axis']==axis and json.loads(r['magnitude'])==level and r['ns'] in zero]
                assert len(branch)==len(zero)
                rate=sum(full(r) for r in branch)/len(zero)
                record['rates'].append([level,rate])
            for level,rate in record['rates']:
                if rate<.8:
                    mid=(prev+level)/2
                    record['interval']=[prev,mid,level]
                    for x in record['interval']:
                        if x!=0:cases.append((label(axis,x),axis,x))
                    break
                prev=level
        result[axis]=record
    return result,cases
def main(ds,mode,root,out,binary):
    assert ds in SPEC['datasets'] and mode in SPEC['modes']
    f=root/'fixture';ref=root/'reference'/'reference.json'
    lock=read(f/'lock.json');truth=read(ref)
    assert lock['dataset']==ds and len(lock['frames'])==len(truth)==32
    assert digest(f/'map.pcd')==lock['map_sha256']
    for x in lock['frames']:assert digest(f/x['scan'])==x['sha256']
    req=read(HERE/'e03-screen.json')
    assert req['dataset']==ds
    assert digest(binary)==req['binary_sha256']
    assert digest(f/'lock.json')==req['fixture_lock_sha256'] and digest(ref)==req['reference_sha256']
    assert os.environ.get('OMP_NUM_THREADS')=='1'
    out.mkdir(parents=True,exist_ok=True)
    rows,recs=collect(binary,f,truth,lock['frames'],grid(),'screen',mode,out)
    b,g=bracket(rows)
    rr,rrr=collect(binary,f,truth,lock['frames'],g,'reserve',mode,out)
    meta=dict(dataset=ds,mode=mode,binary_sha256=digest(binary),fixture_lock_sha256=digest(f/'lock.json'),
              reference_sha256=digest(ref),map_sha256=lock['map_sha256'],revision=os.environ.get('GITHUB_SHA'),
              runner=os.environ.get('ImageVersion'),cpu_model=next((x.split(':',1)[1].strip() for x in Path('/proc/cpuinfo').read_text().splitlines() if x.startswith('model name')),'unknown'),
              complete=True,promotion=False,formal_accuracy=False,reference_generated=True,
              screen=recs,reserve=rrr,brackets=b)
    (out/'receipt.json').write_text(json.dumps(meta,indent=2)+'\n')
if __name__=='__main__':
    main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
