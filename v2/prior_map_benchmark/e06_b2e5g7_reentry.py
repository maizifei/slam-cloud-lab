"""Evaluator-only full-map support exit/reentry events, on frozen per-epoch outputs."""
import csv, hashlib, json, math, sys
from collections import Counter
from pathlib import Path
from itertools import groupby

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def rows(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
def index(p):
    r=rows(p);a={int(x['stamp_ns']):x for x in r};assert len(r)==len(a);return a
def metrics(ts,a):
    c=Counter(a[t][0] for t in ts);e=[a[t][1] for t in ts if a[t][0]!='missing']
    return dict(expected=len(ts),**{k:c[k] for k in ('correct','intermediate','danger','missing')},matched=len(e),rmse_m=math.sqrt(sum(v*v for v in e)/len(e)) if e else None)
def series(p,ep,clskey,poskey,summary):
    a=index(p);assert sorted(a)==ep
    z={}
    for t,r in a.items():
        c=r[clskey];assert c in ('correct','intermediate','danger','missing')
        v=None if c=='missing' else float(r[poskey])
        assert v is None or math.isfinite(v) and v>=0
        z[t]=(c,v)
    m=metrics(ep,z)
    for key in ('expected','matched','correct','intermediate','danger','missing'):assert m[key]==summary[key],(key,m,summary)
    if m['rmse_m'] is not None:assert math.isclose(m['rmse_m'],summary['rmse_m'],rel_tol=1e-9,abs_tol=1e-9)
    return z
def segments(ep,s):
    groups=[];block=[]
    for t in ep:
        if block and (s[t]!=s[block[-1]] or t-block[-1]>1_000_000_000):
            groups.append(block);block=[]
        block.append(t)
    if block:groups.append(block)
    return [dict(kind=s[g[0]],begin_ns=g[0],end_ns=g[-1],epochs=len(g),span_s=(g[-1]-g[0])/1e9) for g in groups]
def episodes(seg):
    out=[];high=None;low=None
    for g in seg:
        if g['kind']=='HIGH_75_100' and g['span_s']>=3:
            if low is not None:out.append(dict(last_sustained_high=high,low=low,reentry=g));low=None
            high=g
        elif high is not None and low is None and g['kind']=='LOW_0_25' and g['span_s']>=2:low=g
    if low is not None:out.append(dict(last_sustained_high=high,low=low,reentry=None))
    return out
def recovery(ts,a):
    run=[];first=None
    for t in ts:
        if a[t][0]!='correct':run=[];continue
        if run and t-run[-1]>500_000_000:run=[]
        run.append(t)
        if len(run)==5:first=run[0];break
    return dict(metrics=metrics(ts,a),first_five_correct_begin_ns=first,first_five_correct_delay_s=(first-ts[0])/1e9 if first is not None else None,observed_5_consecutive_correct=first is not None)
def main(ds,cv,s1,s4,s5,s2,s3,out):
    out.mkdir(parents=True,exist_ok=True)
    c=read(cv/'result.json');assert c['stage']=='E06-B2-E5-G5' and c['dataset']==ds and sha(cv/'support-all.csv')==c['support_sha256']
    r=index(cv/'support-all.csv');ep=sorted(r);s={t:x['stratum'] for t,x in r.items()};assert len(ep)==c['expected'] and Counter(s.values())==c['counts']
    methods={};locks={}
    def add(name,p,cl,pos,m):
        methods[name]=series(p/'per-epoch.csv',ep,cl,pos,m);locks[name]=dict(result_sha256=sha(p/'result.json'),epochs_sha256=sha(p/'per-epoch.csv'))
    names=('S1_ONLINE','S4_OFFLINE','S5_OFFLINE') if ds=='D03' else ('S1_ONLINE','S4_ONLINE','S5_LIO_DELTA_ONLINE')
    assert set(names)==set(c['source_locks'])
    for name,p in zip(names,[s1,s4,s5]):
        j=read(p/'result.json');lock=c['source_locks'][name]
        assert j['dataset']==ds and sha(p/'result.json')==lock['result_sha'] and sha(p/'per-epoch.csv')==lock['epochs_sha']
        add(name,p,'class','xyz_m',lock['metrics'])
    if ds=='D04':
        j=read(s2/'result.json');assert j['dataset']==ds and j['transport_gate']
        for n,prefix in [('LIDAR_CENTER','lidar'),('IMU_CENTER','imu')]:add('S2_'+n,s2,prefix+'_class',prefix+'_xyz_m',j['interpretations'][n]['metrics'])
        j=read(s3/'result.json');assert j['dataset']==ds and j['transport_gate'] and j['native_manifest_semantic_equal']
        add('S3_MAP_OFF',s3,'map_class','map_xyz_m',j['map_absolute'])
        add('S3_LIO_SINGLE_ANCHOR_CONTEXT',s3,'lio_class','lio_xyz_m',j['lio_single_common_anchor'])
    seg=segments(ep,s);events=episodes(seg)
    for e in events:
        b=e['low']['begin_ns'];rr=e['reentry'];end=rr['begin_ns'] if rr else ep[-1]+1
        inside=[t for t in ep if b<=t<end];post=[t for t in ep if rr and end<=t<end+10_000_000_000]
        before=[t for t in ep if e['last_sustained_high']['end_ns']-10_000_000_000<t<=e['last_sustained_high']['end_ns']]
        e['methods']={k:dict(before=metrics(before,a),exit_to_reentry=metrics(inside,a),first_10s_after_reentry=recovery(post,a) if post else None) for k,a in methods.items()}
    d=dict(stage='E06-B2-E5-G7',dataset=ds,expected=len(ep),strata_counts=c['counts'],source_locks=locks,coverage_sha256=c['support_sha256'],strata={k:{h:metrics([t for t in ep if s[t]==h],a) for h in sorted(set(s.values()))} for k,a in methods.items()},events=events,policy='Evaluator-only rigid reference support strata. Segment same stratum with <=1s gaps; sustained HIGH >=3s span, sustained LOW >=2s span; first LOW after qualifying HIGH to first subsequent sustained HIGH; unreentered explicitly retained. Post-reentry first 10s, five contiguous correct samples with <=0.5s gaps; diagnostic observed sequence, not online recovery guarantee. S3 LIO fixed single-anchor context only. D03 offline arms remain offline; no S2/S3 D03 score available in frozen input.',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
    (out/'segments.json').write_text(json.dumps(seg,indent=2)+'\n')
    print('Dataset',ds,'events',len(events),'methods',list(methods),flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
