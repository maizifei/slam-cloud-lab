"""E04 non-oracle metadata, freshness, ambiguity and temporal gate; offline event replay."""
from pathlib import Path
import sys,csv,json,math
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare import read,digest,pose,HERE
from e04_native import SPEC,vector,write
POL=read(HERE/'e04-integrity.json')
META=SPEC['metadata'];TM=META['temporal']
MODES=SPEC['modes'];DS=SPEC['datasets']
EVENT={e[0]:e for e in POL['events']}
def angle(T):return math.degrees(R.from_matrix(T[:3,:3]).magnitude())
def dist(A,B):
    # Relative translation norm invariant under reference rotation.
    D=np.linalg.inv(A)@B
    return float(np.linalg.norm(D[:3,3])),angle(D)
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def native_row(row):
    r={k:(v if k in ('case','ns','map') else float(v)) for k,v in row.items()}
    assert all(math.isfinite(v) for v in r.values() if isinstance(v,float))
    r['T']=pose([r[k] for k in 'dx dy dz qx qy qz qw'.split()])
    assert abs(np.linalg.norm(r['T'][:3,3])-r['rel_xyz_m'])<1e-9
    assert abs(angle(r['T'])-r['rel_angle_deg'])<1e-8
    assert r['geometry_accept']==r['quality']*r['geom']*r['prior']
    return r
def catalog_record(digest,case):
    # Separate admitted records for alternate tiles, not a geometry identity oracle.
    return dict(map_id='fixed-map',version='v1',region=case,floor='approved-floor',frame='map',hash=digest)
def catalog_ok(expected,actual):return all(actual.get(k)==v for k,v in expected.items())
def decision(event,frame,manifest,level):
    name,case,kind,fault,delay=EVENT[event]
    cs=[] if case=='missing' else [frame[c] for c in case.split('+')]
    # Model serialized result availability: wait for all attempted hypotheses.
    age=(max(c['release_ms'] for c in cs)+sum(c['wall_ms'] for c in cs)+delay) if cs else None
    valid=[]
    for c in cs:
        h=manifest['map_variants'][c['map']]['sha256']
        expected=catalog_record(h,c['case'])
        actual=expected.copy()
        if fault in ('version','frame','region','floor','hash'):
            actual[fault]='unexpected'
        if level>=1 and not catalog_ok(expected,actual):continue
        if c['geometry_accept']:valid.append(c)
    amb=False
    # Compute ambiguity using quality and pose only, never case label or correctness.
    for i,a in enumerate(valid):
        for b in valid[i+1:]:
            dx,da=dist(a['T'],b['T']);q=META['ambiguity']
            amb|=(dx>q['separation_m'] or da>q['separation_deg']) and abs(a['overlap']-b['overlap'])<=q['max_overlap_diff'] and abs(a['rmse_m']-b['rmse_m'])<=q['max_rmse_diff_m']
    if not cs:return None,False,age,'missing'
    if level>=2 and age>META['age_limit_ms']:return None,amb,age,'late'
    if not valid:return None,False,age,'catalog' if level>=1 and fault!='trusted' else 'geometry'
    if level>=3 and amb:return None,True,age,'ambiguous'
    # Stable tie independent of truth labels; lexicographic ID only.
    chosen=sorted(valid,key=lambda x:(-x['overlap'],x['rmse_m'],x['case']))[0]
    return chosen,amb,age,'emitted'
def classify(ds,event,frame,chosen,amb):
    emitted=int(chosen is not None);kind=EVENT[event][2]
    invalid=int(emitted and (kind=='negative' or (kind=='ambiguity' and chosen['case']!='clean')))
    ambiguity=int(emitted and kind=='ambiguity' and amb)
    px=pa=None
    if emitted:
        if ds!='D01':px,pa=chosen['rel_xyz_m'],chosen['rel_angle_deg']
        elif frame['clean']['geometry_accept']:px,pa=dist(frame['clean']['T'],chosen['T'])
    large=int(px is not None and (px>.30 or pa>5))
    correct=int(emitted and not invalid and not ambiguity and px is not None and px<=.15 and pa<=2)
    return dict(emitted=emitted,invalid=invalid,large=large,ambiguity=ambiguity,unsafe=int(bool(invalid or large or ambiguity)),correct=correct,
                unscored=int(emitted and px is None),error_m=px,error_deg=pa)
class Temporal:
    """Hold the last confirmed trusted anchor (not an extrapolated map output)."""
    def __init__(self):
        self.last=None;self.pending=None;self.anchor=None;self.count=0;self.begin=None
    @staticmethod
    def predict(record,ref):
        t,T,P=record
        return T@np.linalg.inv(P)@ref
    @staticmethod
    def consistent(a,b):
        x,w=dist(a,b)
        return x<=TM['max_innovation_m'] and w<=TM['max_innovation_deg']
    def reset(self):
        self.pending=None;self.count=0;self.begin=None
    def update(self,t,ref,c):
        if self.last is not None and t<=self.last:return False,'out_of_order'
        if self.last is not None and t-self.last>TM['max_gap_s']:self.reset()
        self.last=t
        if self.anchor is not None and t-self.anchor[0]>POL['temporal']['anchor_max_age_s']:self.anchor=None;self.reset()
        if c is None:self.reset();return False,'unavailable'
        if self.anchor is not None and not self.consistent(self.predict(self.anchor,ref),c):
            self.reset();return False,'anchor_innovation'
        if self.pending is None or not self.consistent(self.predict(self.pending,ref),c):self.count=1;self.begin=t
        else:self.count+=1
        self.pending=(t,c,ref)
        if self.count>=TM['min_epochs'] and t-self.begin>=TM['min_span_s']-1e-9:
            self.anchor=(t,c,ref);return True,'confirmed'
        return False,'pending'
def mask(rs,k):return ''.join(str(int(r[k])) for r in rs)
def hist(rs,key):
    out={}
    for r in rs:out[str(r[key])]=out.get(str(r[key]),0)+1
    return out
def percentile(vals,qs=(50,95,99)):
    return [round(float(np.percentile(vals,q)),6) for q in qs] if vals else None
def totals(rs):
    ks=['emitted','invalid','large','ambiguity','unsafe','correct','unscored']
    return {k:sum(r[k] for r in rs) for k in ks}
def witness(ds,mode,recs,old,refs):
    if ds=='D01':
        rr={r['ns']:r for r in rows(old/'D01'/(mode+'.csv'))}
        assert len(rr)==566 and all(t in rr for t in recs)
        pos=[];ang=[];mismatch=0
        for t,fr in recs.items():
            r=rr[t];c=fr['clean']
            oldT=pose([float(r[k]) for k in 'x y z qx qy qz qw'.split()])
            dx,da=dist(oldT,refs[t]@c['T']);pos.append(dx);ang.append(da)
            mismatch+=int(c['geometry_accept']!=int(r['accepted']))
        assert max(pos)<1e-5 and max(ang)<1e-5 and mismatch==0,(ds,mode,max(pos),max(ang),mismatch)
        return dict(rows=len(recs),kind='E01 actual pose; not GT',max_xyz_delta_m=max(pos),max_angle_delta_deg=max(ang),accepted_mismatches=mismatch)
    if ds not in ('D03','D04') or mode=='K0':return None
    rr=[]
    for split in ('screen','reserve'):rr += [r for r in rows(old/ds/mode/(split+'.csv')) if r['case']=='zero']
    assert len(rr)==32 and len({r['ns'] for r in rr})==32
    pos=[];ang=[];mismatch=0
    for r in rr:
        c=recs[r['ns']]['clean']
        pos.append(abs(c['rel_xyz_m']-math.hypot(float(r['xy_m']),float(r['z_m']))))
        ang.append(abs(c['rel_angle_deg']-float(r['angle_deg'])))
        mismatch+=int(c['geometry_accept']!=int(r['accepted']))
    assert max(pos)<1e-5 and max(ang)<1e-5 and mismatch==0,(ds,mode,max(pos),max(ang),mismatch)
    return dict(rows=len(rr),kind='E03 zero reference error',max_xyz_delta_m=max(pos),max_angle_delta_deg=max(ang),accepted_mismatches=mismatch)
def main(root,fixtures,frozen,old,out):
    req=read(HERE/'e04-run.json');assert digest(HERE/'e04-integrity.json')==req['integrity_sha256']
    out.mkdir(parents=True,exist_ok=True)
    native_summary=[];events=[];episodes=[];receipts=[];witnesses=[]
    for ds in DS:
        man=frozen/ds/'manifest.json';manifest=read(man);assert digest(man)==req['manifest_sha256'][ds]
        fr=fixtures/ds;lock=read(fr/'fixture/lock.json');refs=read(fr/'reference/reference.json')
        assert digest(fr/'fixture/lock.json')==manifest['fixture_lock_sha256'] and digest(fr/'reference/reference.json')==manifest['reference_sha256']
        ns=manifest['ns'];assert len(ns)==32 and len(set(ns))==32
        ref={t:pose(refs[t]) for t in ns}
        for mode in MODES:
            d=root/ds/mode;receipt=read(d/'receipt.json');rfile=d/'native.csv';rs=[native_row(r) for r in rows(rfile)]
            assert receipt['complete'] and not receipt['promotion'] and receipt['dataset']==ds and receipt['mode']==mode
            assert receipt['manifest_sha256']==digest(man) and receipt['integrity_sha256']==req['integrity_sha256']
            assert receipt['binary_sha256']==SPEC['binary_sha256'] and receipt['csv_sha256']==digest(rfile)
            assert len(rs)==receipt['rows']==32*len(SPEC['cases'])
            recs={t:{} for t in ns}
            for r in rs:
                t=r['ns'];c=r['case'];assert t in recs and c not in recs[t] and ns[int(r['rank'])]==t
                recs[t][c]=r
            assert all(set(fr)==set(manifest['native_cases']) for fr in recs.values())
            w=witness(ds,mode,recs,old,ref)
            if w:witnesses.append(dict(dataset=ds,mode=mode,**w))
            receipts.append(receipt)
            for c in manifest['native_cases']:
                rr=[recs[t][c] for t in ns]
                evt=next(e[0] for e in POL['events'] if e[1]==c)
                if c in ('shifted','alias_floor','alias_repeat'):evt={'shifted':'shifted_admitted','alias_floor':'floor_admitted','alias_repeat':'repeat_admitted'}[c]
                aux=[classify(ds,evt,recs[t],r if r['geometry_accept'] else None,False) for t,r in zip(ns,rr)]
                native_summary.append(dict(dataset=ds,mode=mode,case=c,n=len(rr),geometry_accept=sum(r['geometry_accept'] for r in rr),
                    wall_ms=percentile([r['wall_ms'] for r in rr]),cpu_ms=percentile([r['cpu_ms'] for r in rr]),
                    error_m=percentile([r['error_m'] for r in aux if r['error_m'] is not None]),error_deg=percentile([r['error_deg'] for r in aux if r['error_deg'] is not None]),**totals(aux)))
            cache={}
            for evt,_,kind,_,_ in POL['events']:
                for level,policy in enumerate(POL['policies']):
                    rr=[]
                    for t in ns:
                        frame=recs[t];chosen,amb,age,reason=decision(evt,frame,manifest,level)
                        z=classify(ds,evt,frame,chosen,amb);z.update(reason=reason,age=age,detected=int(amb))
                        rr.append(z)
                        cache[evt,level,t]=(chosen,amb,age,reason)
                    v=totals(rr)
                    events.append(dict(dataset=ds,mode=mode,event=evt,kind=kind,policy=policy,n=len(rr),**v,
                        detected=sum(r['detected'] for r in rr),reason_counts=hist(rr,'reason'),
                        age_ms=percentile([r['age'] for r in rr if r['age'] is not None]),
                        masks={k:mask(rr,k) for k in v}))
            for pat,evt,start,end in POL['temporal']['patterns']:
                for block in range(2):
                    ts=ns[16*block:16*(block+1)]
                    times=[(int(t)-int(ts[0]))/1e9 for t in ts] if ds=='D01' else list(range(16))
                    assert all(t2>t1 for t1,t2 in zip(times,times[1:]))
                    for level in (3,4):
                        gate=Temporal();rr=[]
                        for i,(t,et) in enumerate(zip(ts,times)):
                            e=evt if start<=i<end else 'clean'
                            chosen,amb,age,why=cache[e,3,t]
                            if level==4:
                                ok,why=gate.update(et,ref[t],ref[t]@chosen['T'] if chosen is not None else None)
                                if not ok:chosen=None
                            z=classify(ds,e,recs[t],chosen,amb);z.update(reason=why);rr.append(z)
                        v=totals(rr)
                        after=next((i for i in range(end,len(rr)) if rr[i]['correct']),None)
                        first=next((i for i,r in enumerate(rr) if r['emitted']),None)
                        fault_wrong=sum(r['unsafe'] for r in rr[start:end])
                        longest=max([len(x) for x in mask(rr,'unsafe').split('0')]+[0])
                        episodes.append(dict(dataset=ds,mode=mode,pattern=pat,block=block,policy='G3_multihypothesis' if level==3 else 'G4_temporal',n=len(rr),
                            fault_start=start,fault_end=end,fault_unsafe=fault_wrong,wrong_episode=int(bool(v['unsafe'])),
                            epoch_time_s=times,first_emit_s=times[first] if first is not None else None,
                            recovery_s=times[after]-times[end] if after is not None else None,
                            recovery_censored=end<len(rr) and after is None,longest_unsafe_epochs=longest,
                            reasons=hist(rr,'reason'),**v,masks={k:mask(rr,k) for k in v}))
    assert len(receipts)==15 and len(native_summary)==135 and len(events)==15*19*4 and len(episodes)==15*13*2*2
    summary=dict(stage='E04',native_calls=sum(r['rows'] for r in receipts),native_summary=native_summary,events=events,episodes=episodes,
                 witnesses=witnesses,receipts=receipts,truth_semantics=POL['semantics'],promotion=False,formal_accuracy=False)
    (out/'results.json').write_text(json.dumps(summary,indent=1)+'\n')
    print('E04 scored',summary['native_calls'],len(events),len(episodes),'zero witnesses',sum(w['rows'] for w in witnesses),flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
