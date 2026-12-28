"""Independent R4 scalar/event rescore. No native absolute outputs retained; errors are not recomputed."""
from pathlib import Path
import csv,json,sys,math
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import HERE,read,digest
from e05_bounded import S,seed,err
Q=read(HERE/'e05-d07-r4.json')
H=('H_L_start','H_I_start','H_L_next','H_I_next')
CASES=['zero','L1_0','L1_1','L2_0','L2_1','L3_0','L3_1','wrong_anchor']
GROUPS=['zero','L1','L2','L3','wrong_anchor']
def loadcsv(p):
    with p.open() as f:return list(csv.DictReader(f))
def quant(x):return [round(float(t),8) for t in np.percentile(x,[50,95,99,100])] if len(x) else None
def b(x):return str(int(bool(x)))
def main(root,out):
    p=root/'qualification/qualification.json';q=read(p);ev=root/'evaluator/index.json';e=read(ev)
    assert q['files']==Q['files'] and q['timing_association_scan_start'] and q['geometry_witness_count']==32 and q['geometry_witness_map']
    assert q['consumer_index_sha256']==e['consumer_index_sha256']==Q['r3_consumer_index_sha256'] and digest(ev)==q['evaluator_index_sha256']
    for k in ('registration_ready','pose_frame_verified','independent_gt','formal_accuracy','promotion'):assert not q[k]
    tape=root/'qualification/association.csv';assert digest(tape)==q['association_csv_sha256']
    tt=loadcsv(tape);assert len(tt)==8222 and [int(x['scan_index']) for x in tt]==list(range(8222))
    assert [int(x['reference_row']) for x in tt]==list(range(8221))+[-1]
    assert [int(x['r3_end_reference_row']) for x in tt]==list(range(1,8221))+[-1,-1]
    assert all(abs(float(x['delta_us']))<=2 for x in tt[:-1])
    assert abs(max(abs(float(x['delta_us'])) for x in tt[:-1])-q['max_scan_start_delta_us'])<1e-12
    assert all(int(x['end_relative_ns'])-int(x['start_relative_ns']) in range(90000000,110000001) for x in tt)
    assert max(abs(int(x['header_minus_start_ns'])) for x in tt)==q['header_start_max_error_ns']
    assert all(int(y['start_relative_ns'])>int(x['start_relative_ns']) for x,y in zip(tt,tt[1:]))
    rr=sorted(e['reference'],key=lambda x:x['rank']);assert len(rr)==32 and [x['rank'] for x in rr]==list(range(32))
    assert q['primary_hypothesis']==e['primary_hypothesis']=='H_L_start'
    for f in rr:
        t=tt[f['scan_index']]
        assert f['reference_row_start']==int(t['reference_row']) and f['reference_row_next']==int(t['r3_end_reference_row'])
        assert abs(f['start_delta_us']-float(t['delta_us']))<1e-12
        assert len(set(x['query_id'] for x in rr))==32
        for h in H:assert len(f[h])==7 and all(map(math.isfinite,f[h])) and abs(np.linalg.norm(f[h][3:])-1)<1e-5
    res=dict(stage='E05-D07-R4-independent-rescore',source_run=52193830819,source_revision='b9402379e32d82390a4a18516f046534180744a1',diagnostic_only=True,formal_accuracy=False,promotion=False,qualification_sha256=digest(p),evaluator_sha256=digest(ev),tape_sha256=digest(tape),reference_sensitivity={},modes={},pairwise={},limitations=['absolute native poses not retained; scalar errors thresholded, not re-derived','map reference pose semantics and independence unresolved','raw scans not deskewed'])
    for h in H[1:]:
        ee=[err(x[h],x[H[0]]) for x in rr]
        res['reference_sensitivity'][h]={'translation_m_p50_p95_p99_max':quant([x[0] for x in ee]),'rotation_deg_p50_p95_p99_max':quant([x[1] for x in ee])}
    allrows={}
    for m in S['modes']:
        p0=root/m/'diagnostic.csv';rc=read(root/m/'receipt.json')
        assert rc['mode']==m and rc['rows']==256 and rc['complete'] and rc['diagnostic_only'] and not rc['promotion'] and not rc['formal_accuracy']
        assert rc['csv_sha256']==digest(p0) and rc['qualification_sha256']==res['qualification_sha256'] and rc['evaluator_index_sha256']==digest(ev)
        assert rc['binary_sha256']==S['binary_sha256'] and rc['consumer_index_sha256']==Q['r3_consumer_index_sha256']
        assert rc['request_sha256']==digest(HERE/'e05-d07-r4.json') and rc['bounds_request_sha256']==digest(HERE/'e05-request.json')
        assert rc['target_points']==514292 and rc['revision']==res['source_revision']
        rows=loadcsv(p0);idx={(int(x['rank']),x['case']):x for x in rows}
        assert len(rows)==len(idx)==256 and set(idx)=={(i,c) for i in range(32) for c in CASES}
        for (i,c),x in idx.items():
            f=rr[i];r=f[H[0]];assert x['query_id']==f['query_id']
            for k,v in x.items():
                if k not in ('case','query_id','scope') and v!='':assert math.isfinite(float(v)),(m,k,v)
            if c=='zero':s=r;bound=S['zero_bound'];scope='zero'
            elif c=='wrong_anchor':s=rr[(i+16)%32][H[0]];bound=None;scope='wrong_anchor'
            else:
                lv=next(l for l in S['levels'] if l['id']==c[:2]);s=seed(r,i,lv,int(c[-1]));bound=[lv['bound_m'],lv['bound_deg']];scope='bounded'
            assert x['scope']==scope
            se,sa=err(s,r)
            assert abs(se-float(x['initial_xyz_m']))<1e-7 and abs(sa-float(x['initial_angle_deg']))<1e-7
            eligible=se>=S['kidnap']['eligible_translation_m'] or sa>=S['kidnap']['eligible_angle_deg']
            assert x['kidnap_eligible']==(b(eligible) if bound is None else '')
            z=lambda k:float(x[k]);age=z('wall_ms')+S['release_ms']
            quality=z('finite')==1 and z('converged')==1 and z('overlap')>=.45 and 0<=z('rmse_m')<=.30
            geometry=z('planes')>=100 and z('ratio')>=.001
            strict=quality and geometry and z('shift_m')<=2 and z('angle_deg')<=15
            bounded=quality and geometry and z('shift_m')<=bound[0] and z('angle_deg')<=bound[1] if bound is not None else None
            assert x['quality']==b(quality) and x['geometry']==b(geometry) and x['strict']==b(strict) and x['bounded_accept']==(b(bounded) if bounded is not None else '')
            assert abs(z('age_ms')-age)<1e-8 and z('wall_ms')>=0 and z('cpu_ms')>=0
            for h in H:
                good=z(h+'_xyz_m')<=S['thresholds']['good_xyz_m'] and z(h+'_angle_deg')<=S['thresholds']['good_angle_deg']
                danger=z(h+'_xyz_m')>S['thresholds']['danger_xyz_m'] or z(h+'_angle_deg')>S['thresholds']['danger_angle_deg']
                assert x[h+'_solver_good']==b(z('finite')==1 and z('converged')==1 and good)
                for a,v in [('strict',strict),('bounded',bounded)]:
                    for label,t in [('correct',good),('danger',danger)]:
                        assert x[h+'_'+a+'_'+label]==(b(v and t) if v is not None else '')
                        for budget in S['budget_ms']:assert x[h+'_'+a+'_'+label+'_'+str(budget)]==(b(v and t and age<=budget) if v is not None else '')
        allrows[m]=idx
        dst=res['modes'][m]=dict(receipt=rc,groups={})
        for group in GROUPS:
            zs=[x for x in rows if x['case'].startswith(group) and (group!='wrong_anchor' or x['kidnap_eligible']=='1')]
            arm='strict' if group=='wrong_anchor' else 'bounded'
            def su(k):return sum(int(x[k] or 0) for x in zs)
            acc=su('strict' if arm=='strict' else 'bounded_accept')
            d=dict(n=len(zs),accepted=acc,strict_accepted=su('strict'),quality=su('quality'),geometry=su('geometry'),wall_ms_p50_p95_p99_max=quant([float(x['wall_ms']) for x in zs]),cpu_ms_p50_p95_p99_max=quant([float(x['cpu_ms']) for x in zs]),hypotheses={})
            for h in H:
                dd={k:su(h+'_'+k) for k in ['solver_good']+[a+'_'+t+s for a in ('strict','bounded') if a!='bounded' or arm=='bounded' for t in ('correct','danger') for s in ('','_250','_1000')]}
                dd['accepted_error_xyz_m_p50_p95_p99_max']=quant([float(x[h+'_xyz_m']) for x in zs if x['strict' if arm=='strict' else 'bounded_accept']=='1'])
                dd['accepted_error_angle_deg_p50_p95_p99_max']=quant([float(x[h+'_angle_deg']) for x in zs if x['strict' if arm=='strict' else 'bounded_accept']=='1'])
                d['hypotheses'][h]=dd
            dst['groups'][group]=d
    for a,c in [('K5P','K1'),('K5V','K3'),('K2','K3')]:
        res['pairwise'][a+'-'+c]={}
        for g in GROUPS[:-1]:
            dd={}
            for budget in ('','_250','_1000'):
                key=H[0]+'_bounded_correct'+budget
                pairs=[(int(x[key]),int(allrows[c][k][key])) for k,x in allrows[a].items() if k[1].startswith(g)]
                dd[budget or 'all']={j:sum((x,y)==v for x,y in pairs) for j,v in [('both',(1,1)),('only_a',(1,0)),('only_b',(0,1)),('neither',(0,0))]}
            res['pairwise'][a+'-'+c][g]=dd
    out.write_text(json.dumps(res,indent=2)+'\n')
    print('verified 8222 association rows, 32 reference hypotheses, 1536 native rows, all gates and time-budget masks')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
