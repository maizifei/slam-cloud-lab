"""D07 diagnostic B1, identical E05 bounds and frozen native binary; no reference hypothesis selection."""
import csv,json,os,sys,math,time,subprocess
from pathlib import Path
import numpy as np
from prepare import HERE,read,digest
from e05_bounded import S,seed,err,bit
Q=read(HERE/'e05-d07-r4.json')
HYP=('H_L_start','H_I_start','H_L_next','H_I_next')

def inputs(root):
    c=read(root/'consumer/index.json');e=read(root/'evaluator/index.json');q=read(root/'qualification/qualification.json')
    assert digest(root/'consumer/index.json')==Q['r3_consumer_index_sha256']==e['consumer_index_sha256']==q['consumer_index_sha256']
    assert digest(root/'evaluator/index.json')==q['evaluator_index_sha256'] and q['r3_qualification_sha256']==Q['r3_qualification_sha256']
    assert q['timing_association_scan_start'] and q['geometry_witness_count']==32 and q['geometry_witness_map']
    for x in (c,e,q):assert x['diagnostic_only'] and not x['formal_accuracy'] and not x['promotion']
    assert not q['registration_ready'] and not q['pose_frame_verified'] and not q['independent_gt']
    assert digest(root/'consumer'/c['map'])==c['map_sha256']
    a={x['query_id']:x for x in c['queries']};b=sorted(e['reference'],key=lambda x:x['rank'])
    assert len(a)==len(b)==32 and [x['rank'] for x in b]==list(range(32)) and set(a)=={x['query_id'] for x in b}
    for x in a.values():assert digest(root/'consumer'/x['file'])==x['sha256']
    return c,a,b

def tasks(b):
    for f in b:
        rank=f['rank'];r=f['H_L_start']
        yield f,'zero','zero',r,S['zero_bound']
        for level in S['levels']:
            for k in range(S['directions']):yield f,level['id']+'_'+str(k),'bounded',seed(r,rank,level,k),[level['bound_m'],level['bound_deg']]
        yield f,'wrong_anchor','wrong_anchor',b[(rank+S['kidnap']['delta_rank'])%len(b)]['H_L_start'],None

def quality(row,bound):
    shift,angle=float(row['shift_m']),float(row['angle_deg'])
    q=bit(int(row['finite']) and int(row['converged']) and float(row['overlap'])>=.45 and 0<=float(row['rmse_m'])<=.30)
    g=bit(int(row['planes'])>=100 and float(row['ratio'])>=.001)
    strict=bit(q and g and shift<=2 and angle<=15)
    assert strict==int(row['accepted'])
    recovery=bit(q and g and shift<=bound[0] and angle<=bound[1]) if bound is not None else None
    return q,g,strict,recovery

def main(mode,root,binary,out):
    assert mode in S['modes'] and digest(binary)==S['binary_sha256'] and os.environ.get('OMP_NUM_THREADS')=='1'
    c,a,b=inputs(root);todo={};lines=[]
    for f,case,scope,s,bound in tasks(b):
        # Rank token, not source timestamp; native receives only geometric data and explicit synthetic seed.
        key=(case,str(f['rank']));assert key not in todo
        todo[key]=(f,scope,s,bound)
        lines.append(' '.join([*key,str((root/'consumer'/a[f['query_id']]['file']).resolve())]+[format(v,'.17g') for v in s]))
    assert len(todo)==256
    out.mkdir(parents=True,exist_ok=True)
    t=time.monotonic()
    p=subprocess.run(['taskset','-c',str(min(os.sched_getaffinity(0))),str(binary.resolve()),mode,str(root/'consumer'/c['map'])],input='\n'.join(lines)+'\n',text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=2400)
    if p.returncode:raise RuntimeError('native failure '+str(p.returncode)+': '+p.stderr[-2000:])
    headers=[r.split() for r in p.stderr.splitlines() if r.startswith('RECEIPT ')]
    assert len(headers)==1
    _,mm,n,target,setup,rss=headers[0];assert mm==mode and int(n)==256
    native=list(csv.DictReader(p.stdout.splitlines()));assert len(native)==256
    rows=[]
    for row,line in zip(native,lines):
        key=(row['case_id'],row['ns']);assert list(key)==line.split()[:2] and key in todo
        f,scope,s,bound=todo.pop(key)
        assert all(math.isfinite(float(v)) for k,v in row.items() if k!='case_id')
        x=[float(row[k]) for k in 'x y z qx qy qz qw'.split()]
        q,g,strict,recovery=quality(row,bound)
        se,sa=err(s,f['H_L_start']);age=float(row['wall_ms'])+S['release_ms']
        d=dict(case=key[0],rank=f['rank'],query_id=f['query_id'],scope=scope,initial_xyz_m=se,initial_angle_deg=sa,kidnap_eligible=bit(se>=S['kidnap']['eligible_translation_m'] or sa>=S['kidnap']['eligible_angle_deg']) if scope=='wrong_anchor' else None,quality=q,geometry=g,strict=strict,bounded_accept=recovery,age_ms=age)
        # Retain scalar native diagnostics, no absolute predicted or reference poses.
        for k in ('finite','converged','points','overlap','rmse_m','planes','ratio','shift_m','angle_deg','read_voxel_ms','fit_ms','gate_ms','wall_ms','cpu_ms','coarse_attempt','coarse_ok','coarse_ms','fine_attempt','coarse_shift_m','coarse_angle_deg'):d[k]=float(row[k])
        for h in HYP:
            e,ad=err(x,f[h])
            good=bit(e<=S['thresholds']['good_xyz_m'] and ad<=S['thresholds']['good_angle_deg'])
            bad=bit(e>S['thresholds']['danger_xyz_m'] or ad>S['thresholds']['danger_angle_deg'])
            d.update({h+'_xyz_m':e,h+'_angle_deg':ad,h+'_solver_good':bit(int(row['converged']) and int(row['finite']) and good),h+'_strict_correct':bit(strict and good),h+'_strict_danger':bit(strict and bad),h+'_bounded_correct':bit(recovery and good) if bound is not None else None,h+'_bounded_danger':bit(recovery and bad) if bound is not None else None})
            for budget in S['budget_ms']:
                for name,accept in [('strict',strict),('bounded',recovery)]:
                    for suffix,value in [('correct',good),('danger',bad)]:
                        d[h+'_'+name+'_'+suffix+'_'+str(budget)]=bit(accept and value and age<=budget) if accept is not None else None
        rows.append(d)
    assert not todo and len(rows)==256
    csvpath=out/'diagnostic.csv'
    with csvpath.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    rec=dict(stage='E05-D07-R4-matrix',dataset='D07',mode=mode,rows=len(rows),primary_hypothesis='H_L_start',hypotheses=list(HYP),consumer_index_sha256=digest(root/'consumer/index.json'),evaluator_index_sha256=digest(root/'evaluator/index.json'),qualification_sha256=digest(root/'qualification/qualification.json'),binary_sha256=digest(binary),request_sha256=digest(HERE/'e05-d07-r4.json'),bounds_request_sha256=digest(HERE/'e05-request.json'),csv_sha256=digest(csvpath),target_points=int(target),setup_ms=float(setup),rss_peak_kib=int(rss),run_s=time.monotonic()-t,warning_lines=len(p.stderr.splitlines())-1,runner=os.environ.get('ImageVersion'),revision=os.environ.get('GITHUB_SHA'),cpu_model=next(x.split(':',1)[1].strip() for x in Path('/proc/cpuinfo').read_text().splitlines() if x.startswith('model name')),diagnostic_only=True,promotion=False,formal_accuracy=False,complete=True)
    (out/'receipt.json').write_text(json.dumps(rec,indent=2)+'\n')
    for case in dict.fromkeys(r['case'] for r in rows):
        rr=[r for r in rows if r['case']==case]
        print(mode,case,len(rr),'primary strict correct/danger',sum(r['H_L_start_strict_correct'] for r in rr),sum(r['H_L_start_strict_danger'] for r in rr),'bounded correct/danger',sum(r['H_L_start_bounded_correct'] or 0 for r in rr),sum(r['H_L_start_bounded_danger'] or 0 for r in rr),flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
