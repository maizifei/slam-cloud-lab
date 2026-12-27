"""Offline D01 evaluator. Match processes have no control coordinates."""
from prepare import MODES, read, digest, local, pose, HERE, LOCK, verify
from pathlib import Path
import json, sys, csv
from decimal import Decimal
from bisect import bisect_right
from statistics import median
import numpy as np
from scipy.spatial.transform import Slerp, Rotation as R
def rms(v):
    return float(np.sqrt(np.mean(np.square(v)))) if len(v) else None
def quant(v,p):return float(np.percentile(v,p))
def rows(path):return list(csv.DictReader(path.open()))
def write(path,lines):
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(lines[0]))
        w.writeheader();w.writerows(lines)
def transform(r):
    return pose([float(r[c]) for c in ['x','y','z','qx','qy','qz','qw']])
def interpolate(t,li,times):
    i=bisect_right(times,t)
    assert 0<i<len(times)
    a,b=times[i-1:i+1]
    assert b-a<200_000_000
    f=(t-a)/(b-a)
    x=np.eye(4);x[:3,3]=(1-f)*li[a][:3,3]+f*li[b][:3,3]
    x[:3,:3]=Slerp([0,1],R.from_matrix(np.stack([li[a][:3,:3],li[b][:3,:3]])))(f).as_matrix()
    return x
def main(raw,root,out,reps):
    assert 1<=reps<=3
    out.mkdir(parents=True,exist_ok=True)
    verify(raw/'source',LOCK['inputs']['source'])
    for name in ['survey.json','control.csv']:assert digest(raw/name)==LOCK['files'][name]['sha256']
    survey=read(raw/'survey.json')
    assert not survey['query_pose_fit']
    U=np.array(survey['map_gravity_aligned_T_utm_map'])
    li=local(raw/'source/local.txt');times=list(li)
    controls=rows(raw/'control.csv')
    anchors=read(HERE/'anchors.json')
    spec=read(HERE/'replay-request.json')
    assert len(controls)==16 and len(anchors['source_ns'])==16
    base=[];stress=[];perf=[];results={};checks={}
    seed_hashes=set();source_revs=set();hardware=set();stats={}
    for rep in range(1,reps+1):
        directory=root/('rep'+str(rep))
        rec=read(directory/'receipt.json')
        assert rec['rep']==rep and rec['binary_digest']==spec['binary_sha256']
        assert rec['map_sha256']==survey['map_sha256']
        assert rec['input_digests']=={k:LOCK['inputs'][k]['extracted_tree_sha256'] for k in rec['input_digests']}
        source_revs.add(rec['source_commit']);hardware.add((rec['runner'],rec['arch'],rec['cpu']))
        seed_hashes.add(rec['seed_digest'])
        assert {r['mode'] for r in rec['methods']}==set(MODES)
        for meta in rec['methods']:
            m=meta['mode']
            path=directory/(m+'.csv')
            assert digest(path)==meta['csv_sha256']
            d=rows(path)
            ns=[int(k['ns']) for k in d]
            assert len(ns)==566 and sorted(set(ns))==ns and all(k['case_id']=='nominal' for k in d)
            if 'ns' not in checks:checks['ns']=ns
            assert checks['ns']==ns
            signature=[[v for k,v in row.items() if not k.endswith('_ms')] for row in d]
            if m not in checks:checks[m]=signature
            changed=sum(x!=y for x,y in zip(signature,checks[m]))
            good=[int(r['ns']) for r in d if int(r['accepted'])]
            assert len(good)>=2
            def values(name):return [float(r[name]) for r in d]
            perf.append(dict(mode=m,rep=rep,accepted=len(good),basic=sum(values('basic')),nonfinite=566-sum(values('finite')),
                target_points=meta['target_points'],different_non_time_rows=changed,max_gap_s=max(np.diff(good))*1.e-9,
                rss_mib=meta['rss_peak_kib']/1024,setup_ms=meta['setup_ms'],cpu_ms=float(np.mean(values('cpu_ms'))),
                fit_p95=quant(values('fit_ms'),95),gate_p95=quant(values('gate_ms'),95),read_p95=quant(values('read_voxel_ms'),95),
                wall_p50=quant(values('wall_ms'),50),wall_p95=quant(values('wall_ms'),95),wall_p99=quant(values('wall_ms'),99)))
            if rep>1:continue
            def measure(r,epoch,truth):
                t=int(r['ns'])
                correction=np.linalg.inv(li[t])@interpolate(epoch,li,times)
                est=(U@transform(r)@correction@np.array([-.073,-.023,-.172,1]))[:3]
                return 100*(est-truth)
            idx={}
            for c in controls:
                epoch=int(Decimal(c['timestamp'])*10**9);j=bisect_right(ns,epoch)-1
                assert j>=0 and 0<=epoch-ns[j]<1_100_000_000
                truth=np.array([float(c[k]) for k in ['easting','northing','height']])
                idx[ns[j]]=c['point_id'],epoch,truth
                r=d[j]
                e=measure(r,epoch,truth)
                u=bisect_right(good,epoch)-1
                assert u>=0
                g=d[bisect_right(ns,good[u])-1]
                h=measure(g,epoch,truth)
                base.append(dict(mode=m,point=c['point_id'],ns=ns[j],env=c['env'],unused_id=int(c['point_id'] not in survey['map_fit_control_ids']),
                    basic=int(r['basic']),accepted=int(r['accepted']),planes=int(r['planes']),ratio=float(r['ratio']),finite=int(r['finite']),
                    raw_xy_cm=float(np.linalg.norm(e[:2])),raw_z_cm=e[2],raw_3d_cm=float(np.linalg.norm(e)),age_ms=(epoch-ns[j])/1e6,
                    propagated_xy_cm=float(np.linalg.norm(h[:2])),propagated_z_cm=h[2],last_accepted_age_s=(epoch-good[u])/1e9))
            assert [str(x) for x in idx]==anchors['source_ns']
            sp=directory/(m+'-stress.csv')
            assert digest(sp)==meta['stress']['csv_sha256']
            ss=rows(sp)
            assert len(ss)==128 and {(int(r['ns']),r['case_id']) for r in ss}=={(x,k) for x in idx for k in anchors['offsets']}
            for r in ss:
                point,t,truth=idx[int(r['ns'])]
                e=measure(r,t,truth);xy=float(np.linalg.norm(e[:2]))
                b=int(r['basic']);a=int(r['accepted'])
                stress.append(dict(mode=m,point=point,ns=r['ns'],case=r['case_id'],basic=b,accepted=a,finite=int(r['finite']),xy_cm=xy,z_cm=e[2],
                    basic_good=int(b and xy<=15),basic_bad=int(b and xy>30),good=int(a and xy<=15),bad=int(a and xy>30)))
    assert len(seed_hashes)==len(source_revs)==len(hardware)==1
    common=set.intersection(*[{r['point'] for r in base if r['mode']==m and r['accepted']} for m in MODES])
    for m in MODES:
        b=[r for r in base if r['mode']==m]
        s=[r for r in stress if r['mode']==m]
        p=[r for r in perf if r['mode']==m]
        q={k:median([r[k] for r in p]) for k in p[0] if k not in ('mode','rep','different_non_time_rows')}
        q.update(changed_rows_total=sum(r['different_non_time_rows'] for r in p),
            finite_controls=sum(r['finite'] for r in b),accepted_controls=sum(r['accepted'] for r in b),
            raw_xy_cm=rms([r['raw_xy_cm'] for r in b if r['finite']]),raw_z_cm=rms([r['raw_z_cm'] for r in b if r['finite']]),
            nine_xy_cm=rms([r['raw_xy_cm'] for r in b if r['finite'] and r['unused_id']]),
            common_xy_cm=rms([r['raw_xy_cm'] for r in b if r['point'] in common]),
            bridge_xy_cm=rms([r['propagated_xy_cm'] for r in b]),bridge_max_xy_cm=max(r['propagated_xy_cm'] for r in b),
            stress={k:sum(r[k] for r in s) for k in ('basic','basic_good','basic_bad','accepted','good','bad')})
        results[m]=q
        print(m,*(round(q[k],3) if q[k]!=None else '-' for k in ['raw_xy_cm','common_xy_cm','bridge_xy_cm','accepted','wall_p95','cpu_ms','rss_mib','changed_rows_total']),q['stress'])
    write(out/'controls.csv',base);write(out/'stress.csv',stress);write(out/'resources.csv',perf)
    report=dict(native_commit=next(iter(source_revs)),seed_digest=next(iter(seed_hashes)),hardware=list(next(iter(hardware))),
                repetitions=reps,controls=16,common=sorted(common),nominal_frames=566,perturbations_per_mode=128,results=results,
                same_algorithm_outputs_identical=all(r['different_non_time_rows']==0 for r in perf) if reps>1 else None,
                development_only=True,promotion=False,online_hf=False)
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:4]),int(sys.argv[4]))
