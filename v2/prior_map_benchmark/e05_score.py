"""Independent score/recheck for E05-A once all 12 native artifacts finish."""
from pathlib import Path
import csv,json,math,sys
from collections import defaultdict
import numpy as np
from prepare import HERE,read,digest
S=read(HERE/'e05-request.json')
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))
def qualify(r):
    # Recompute all evaluator bits from native scalar witness, no pose labels in solver.
    n=lambda k:float(r[k])
    i=lambda k:int(n(k))
    q=int(bool(i('finite') and i('converged') and n('overlap')>=.45 and 0<=n('rmse_m')<=.30))
    g=int(n('planes')>=100 and n('ratio')>=.001)
    strict=int(bool(q and g and n('shift_m')<=2 and n('correction_angle_deg')<=15))
    good=int(n('error_xyz_m')<=.15 and n('error_angle_deg')<=2)
    bad=int(n('error_xyz_m')>.30 or n('error_angle_deg')>5)
    assert [q,g,strict,good,bad]==[i(k) for k in ('quality','geometry','strict','good','bad')]
    assert i('strict_correct')==strict*good and i('strict_danger')==strict*bad and abs(n('age_ms')-n('wall_ms')-S['release_ms'])<1e-8
    if r['scope']=='wrong_anchor':
        assert r['case']=='wrong_anchor' and r['bounded_accept']==''
        assert i('kidnap_eligible')==int(n('initial_xyz_m')>=5 or n('initial_angle_deg')>=45)
        accept=None
    else:
        b=S['zero_bound'] if r['scope']=='zero' else next([x['bound_m'],x['bound_deg']] for x in S['levels'] if r['case'].startswith(x['id']+'_'))
        accept=int(bool(q and g and n('shift_m')<=b[0] and n('correction_angle_deg')<=b[1]))
        assert [accept,accept*good,accept*bad]==[i(k) for k in ('bounded_accept','bounded_correct','bounded_danger')]
    for lim in S['budget_ms']:
        assert i('strict_correct_'+str(lim))==int(strict and good and n('age_ms')<=lim)
        assert i('strict_danger_'+str(lim))==int(strict and bad and n('age_ms')<=lim)
        if accept is not None:
            assert i('bounded_correct_'+str(lim))==int(accept and good and n('age_ms')<=lim)
            assert i('bounded_danger_'+str(lim))==int(accept and bad and n('age_ms')<=lim)
def quant(v):
    return [float(np.percentile(v,p)) for p in (50,95,99)] if v else None
def count(rr,k):return sum(int(float(r[k])) for r in rr if r[k]!='')
def summarize(rr,scope):
    d=dict(n=len(rr),wall_ms=quant([float(r['wall_ms']) for r in rr]),cpu_ms=quant([float(r['cpu_ms']) for r in rr]),
        errors_xyz_m=quant([float(r['error_xyz_m']) for r in rr]),errors_deg=quant([float(r['error_angle_deg']) for r in rr]))
    for k in ('quality','geometry','solver_good','coarse_attempt','coarse_ok','fine_attempt','strict','strict_correct','strict_danger'):
        d[k]=count(rr,k)
    if scope!='wrong_anchor':
        for k in ('bounded_accept','bounded_correct','bounded_danger'):d[k]=count(rr,k)
    else:d['kidnap_eligible']=count(rr,'kidnap_eligible')
    for budget in S['budget_ms']:
        d['late_'+str(budget)]=sum(float(r['age_ms'])>budget for r in rr)
        for gate in ('strict','bounded'):
            if gate=='bounded' and scope=='wrong_anchor':continue
            for status in ('correct','danger'):
                k=gate+'_'+status+'_'+str(budget);d[k]=count(rr,k)
    return d
def compare(a,b,gate,lim):
    n=gate+'_correct'+('_'+str(lim) if lim else '')
    bad=gate+'_danger'+('_'+str(lim) if lim else '')
    assert set(a)==set(b)
    p=[(int(a[k][n]),int(b[k][n])) for k in a]
    return dict(n=len(p),both=sum(x==y==1 for x,y in p),base_only=sum(x==1 and y==0 for x,y in p),
                other_only=sum(x==0 and y==1 for x,y in p),neither=sum(x==y==0 for x,y in p),base_danger=count(a.values(),bad),other_danger=count(b.values(),bad))
def main(root,old,out):
    summaries=[];pairs=[];witnesses=[];receipts=[]
    for ds in S['datasets']:
        methods={}
        for mode in S['modes']:
            d=root/ds/mode;r=read(d/'receipt.json');rr=csvrows(d/'bounded.csv')
            assert r['complete'] and r['dataset']==ds and r['mode']==mode and r['rows']==len(rr)==256
            assert r['binary_sha256']==S['binary_sha256'] and r['request_sha256']==digest(HERE/'e05-request.json') and r['csv_sha256']==digest(d/'bounded.csv')
            assert r['fixture_sha256']==S['locks'][ds]['fixture'] and r['reference_sha256']==S['locks'][ds]['reference']
            for x in rr:qualify(x)
            idx={(x['ns'],x['case']):x for x in rr};assert len(idx)==256 and len({x['ns'] for x in rr})==32
            methods[mode]=idx
            prev=[x for split in ('screen','reserve') for x in csvrows(old/ds/mode/(split+'.csv')) if x['case']=='zero']
            assert len(prev)==32
            errors=[];angles=[]
            for x in prev:
                y=idx[x['ns'],'zero'];errors.append(abs(math.hypot(float(x['xy_m']),float(x['z_m']))-float(y['error_xyz_m'])))
                angles.append(abs(float(x['angle_deg'])-float(y['error_angle_deg'])))
                assert int(x['accepted'])==int(y['strict'])
            assert max(errors)<1e-5 and max(angles)<1e-5
            witnesses.append(dict(dataset=ds,mode=mode,rows=len(prev),max_xyz_delta_m=max(errors),max_angle_delta_deg=max(angles)))
            for split in ('all','screen','reserve'):
                for group in ['zero',*[x['id'] for x in S['levels']],'wrong_anchor','wrong_anchor_eligible']:
                    rs=[x for x in rr if (split=='all' or x['split']==split) and
                        (x['case'].startswith(group) if group!='wrong_anchor_eligible' else x['scope']=='wrong_anchor' and x['kidnap_eligible']=='1')]
                    scope='wrong_anchor' if group.startswith('wrong_anchor') else 'bounded'
                    summaries.append(dict(dataset=ds,mode=mode,split=split,group=group,**summarize(rs,scope)))
            receipts.append(r)
        for base,other in [('K1','K5P'),('K3','K5V'),('K4','K5P'),('K4','K5V'),('K2','K5V')]:
            for group in [x['id'] for x in S['levels']]+['wrong_anchor_eligible']:
                for split in ('all','screen','reserve'):
                    def subset(m):
                        return {k:x for k,x in methods[m].items() if (split=='all' or x['split']==split) and
                            (x['case'].startswith(group) if group!='wrong_anchor_eligible' else x['scope']=='wrong_anchor' and x['kidnap_eligible']=='1')}
                    for gate in ('strict','bounded'):
                        if gate=='bounded' and group=='wrong_anchor_eligible':continue
                        for lim in (None,*S['budget_ms']):
                            pairs.append(dict(dataset=ds,base=base,other=other,group=group,split=split,gate=gate,budget_ms=lim,**compare(subset(base),subset(other),gate,lim)))
    result=dict(stage='E05-A',native_calls=sum(x['rows'] for x in receipts),summary=summaries,pairwise=pairs,witnesses=witnesses,receipts=receipts,promotion=False,formal_accuracy=False)
    assert result['native_calls']==3072 and sum(w['rows'] for w in witnesses)==384
    out.mkdir(parents=True,exist_ok=True);(out/'results.json').write_text(json.dumps(result,indent=2)+'\n')
    print('E05 paired scorer verified',result['native_calls'],'calls and',sum(w['rows'] for w in witnesses),'historical zero witnesses')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
