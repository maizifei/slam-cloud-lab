"""Map-4M independent receipt audit. Keep Map-4L strict status unchanged.
Never rewrite original input artifact. A rejected pre-state LIO attempt is
explicitly reported, not counted as a factor. All post-state and map gates
remain strict. No reference track, no ROS runtime required for archived audit.
"""
import bisect,collections as C,csv,hashlib,json,shutil,sys,tempfile
from decimal import Decimal
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation,Slerp
U=Path(__file__).resolve().parent.parent
sys.path[:0]=[str(U/'map1c3b2'),str(U/'map4k'),str(U/'map4i')]
import plan as tape
from h_audit import audit as audit_h,traj,ns
from feedback import row_pose,mat
from audit_feedback import audit as feedback_audit
from schedule import audit as schedule_audit
I,L,A,S,M='/livox/imu','/lio/odom','/map/prior_anchor','/map4/native_imu_cloud','/map/prior_pose'
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def csvrows(p):return list(csv.DictReader(p.open()))
def stats(x):
    a=np.asarray(x,float)
    return dict(n=len(a),p50=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(max(a))) if len(a) else None
def match(x,y,tol=1000):
    assert len(x)==len(y) and all(abs(a-b)<=tol for a,b in zip(x,y)),(len(x),len(y))
def boot_audit(shared):
    z=read(shared/'shared-tape.json')
    actual={p.relative_to(shared).as_posix():sha(p) for p in sorted(shared.rglob('*')) if p.is_file() and p.name!='shared-tape.json'}
    assert actual==z['files'];a,b=[list(tape.rows(shared/n/'bag')) for n in ('full','warmup')]
    assert b==[x for x in a if x[0]==I or tape.epoch(x[2])>=z['cut_ns']]
    for arm,v in [('full',a),('warmup',b)]:
        q=tape.fingerprint(v);assert q==read(shared/arm/'input.json') and tape.compact(q)==z[arm]
    return z
def factors(d,q,s):
    raw={};records={};updates=0;last=None
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','MapAbsolute') and float(g)==.025 and int(ok) in (0,1)
            e=(n,ns(t));assert e not in raw
            raw[e]=dict(epoch_ns=e[1],key_ns=ns(k),dt_s=float(dt),accepted=bool(int(ok)))
        elif 'HF_DIAG_FACTOR,' in line:
            n,t,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            e=(n,ns(t));assert n in ('LioAbsolute','MapAbsolute') and e not in records and status in ('buffered','association_rejected')
            records[e]=(status,k,dt)
        elif 'HF_C3_UPDATE,' in line:updates+=1;last=line.split('HF_C3_UPDATE,',1)[1].strip()
    assert updates>0 and all(e in records for e in raw)
    assert {e for e in raw if e[0]=='LioAbsolute'}=={e for e in records if e[0]=='LioAbsolute'}
    if any(e[0]=='MapAbsolute' for e in raw):assert {e for e in raw if e[0]=='MapAbsolute'}=={e for e in records if e[0]=='MapAbsolute'}
    first=ns((d/'hf_local.tum').open().readline().split()[0]);liot=q[L]['header_ns'];hits={};accepted=C.defaultdict(list);rejected=[];mx=C.defaultdict(float)
    for (n,e),(status,k,dt) in records.items():
        x=raw.get((n,e))
        if n=='LioAbsolute':
            j=bisect.bisect_left(liot,e);i=min((k for k in (j-1,j) if 0<=k<len(liot)),key=lambda k:abs(liot[k]-e))
            assert abs(liot[i]-e)<=1000 and i not in hits;hits[i]=status
        if status=='buffered':
            assert abs(float(dt))<=.0250001 and abs(ns(k)-e-ns(dt))<=1
            if x:assert x['accepted'] and ns(k)==x['key_ns'] and abs(float(dt)-x['dt_s'])<=1e-9
            accepted[n].append(e);mx[n]=max(mx[n],abs(float(dt)))
        else:
            assert n=='LioAbsolute' and x and not x['accepted'] and k==dt=='nan' and abs(x['dt_s'])>.025
            assert e<first and abs(x['key_ns']-first)<=1000
            rejected.append(dict(**x,original_header_ns=liot[i],before_first_state=True,key_is_first_state=True))
    unseen=[t for i,t in enumerate(liot) if i not in hits]
    assert all(t<first for t in unseen)
    assert len(hits)==s['lio_submitted']==len(accepted['LioAbsolute'])+len(rejected)
    assert len(accepted['MapAbsolute'])==s.get('map_submitted',0)
    assert all(v==sorted(set(v)) for v in accepted.values())
    return dict(first_graph_output_ns=first,lio_received=len(liot),lio_attempted=len(hits),lio_buffered=len(accepted['LioAbsolute']),lio_rejected=len(rejected),
        rejected=rejected,pre_graph_unattempted_ns=unseen,all_post_init_lio_associated=True,strict_association_gate_pass=not rejected,
        map_buffered=len(accepted['MapAbsolute']),gnss_buffered=0,max_association_s=dict(mx),optimization_updates=updates,last_update_receipt=last),accepted
def check_run(arm,q):
    d=arm/'run';s=read(d/'adapter_summary.json');ex=read(arm/'execution.json')
    assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive']
    assert [int(x) for x in (d/'imu_received_ns.txt').open()]==q[I]['header_ns']
    ro=read(arm/'lio-roster.json');t=traj(d/'lio_local.tum');assert len(t)==len(ro)==s['lio_received']==q[L]['count']
    assert [x['stamp_ns'] for x in ro]==q[L]['header_ns'] and np.max(abs(t[:,0]*1e9-np.array(q[L]['header_ns'])))<=1000
    assert np.max(abs(t[:,1:]-np.array([x['normalized_pose'] for x in ro])))<2e-9
    assert all(s.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown','lio_pending_at_shutdown','map_pending')) and not s['heading_locked']
    assert not (d/'gnss_received_ns.txt').exists()
    hf=traj(d/'hf_local.tum');op=traj(d/'hf_optimized.tum');span=float(hf[-1,0]-hf[0,0]);gap=float(np.diff(hf[:,0]).max())
    assert len(hf)>1000 and span>(q[I]['header_ns'][-1]-q[I]['header_ns'][0])/1e9-5 and gap<=.2
    f,ab=factors(d,q,s)
    f.update(actual_callbacks_exact=True,optimized_states=len(op),hf_samples=len(hf),hf_span_s=span,hf_max_output_gap_s=gap,
      hf_max_position_step_m=float(np.linalg.norm(np.diff(hf[:,1:4],axis=0),axis=1).max()),execution=ex)
    return s,f,ab
def map_run(arm,out):
    out.mkdir(parents=True,exist_ok=True);d=arm/'run';q=read(arm/'bag-input.json');assert set(q)=={I,L,A,S}
    s,f,ab=check_run(arm,q);P=read(arm/'anchor-plan.json');prep=read(arm/'prepare.json');ep=read(arm/'endpoints.json')
    assert ep['ready'] and ep['gnss_physically_absent'] and ep['fixture_absent'] and prep['sensor_CDR_exact'] and not prep['map_observation_topic_in_bag'] and not prep['archived_map_pose_input']
    cfg=yaml.safe_load((arm/'adapter.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert cfg['enable_map'] and not cfg['enable_gnss'] and cfg['joint_map_enu_mode']=='off'
    cb=read(arm/'producer-callbacks.json');ro=read(arm/'roster.json');expected=[x['source_ns'] for x in ro]
    assert cb['imu']==q[I]['header_ns'] and cb['lio']==q[L]['header_ns'] and cb['scan']==q[S]['header_ns']==expected and cb['anchor']==q[A]['header_ns']==[P['bootstrap_ns']] and not cb['pending'] and not cb['inflight']
    rows=[json.loads(l) for l in (d/'producer.jsonl').open()]
    assert sorted(x['source_ns'] for x in rows)==expected and len(rows)==len(expected)
    lookup={x['source_ns']:x for x in ro};pub=[x for x in rows if x['reason']=='published'];ts=[x['source_ns'] for x in pub]
    assert ts==sorted(set(ts))
    for x in rows:
        if 'geometry' in x:assert x['source_scan_sha256']==lookup[x['source_ns']]['scan_sha256'] and x['seed_lio_ns']==x['source_ns']
    for x in pub:assert 0<=x['source_age_ms']<=400 and x['callback_to_decision_ms']<=400 and x['geometry']['reason']=='accepted' and np.max(abs(np.array(x['T_map_imu'])[:3,3]-x['position_m']))<1e-10
    assert [int(x) for x in (d/'map_prior_received_ns.txt').open()]==ts
    ar=csvrows(d/'map_prior_anchor.csv');assert [x['event'] for x in ar]==['capture','received','bound'] and all(int(x['source_ns'])==P['bootstrap_ns'] for x in ar)
    c,z,a=ar;W,R,B=map(row_pose,ar);t=P['bootstrap_ns']*1e-9
    assert float(c['lo_s'])<=t<=float(c['hi_s']) and 0<float(c['hi_s'])-float(c['lo_s'])<=.075
    assert float(c['state_s'])<P['approval_ns']*1e-9 and abs(float(a['state_s'])-P['approval_ns']*1e-9)<=.075
    assert np.max(abs(R-np.array(P['source_bootstrap']['T_map_imu_at_bootstrap'])))<1e-8 and np.max(abs(B@W-R))<1e-8
    dec=csvrows(d/'map_prior_decisions.csv');submitted=[x for x in dec if x['event']=='submit'];counts=C.Counter(x['event'] for x in dec)
    assert len(dec)==len(ts)==s['map_seen']==s['map_submitted']+s['map_rejected'] and counts['nonmonotonic']==0
    match([ns(x['epoch']) for x in dec],ts)
    match([ns(x['epoch']) for x in submitted],ab['MapAbsolute'])
    for row,x in zip(dec,pub):
        if row['event']!='submit':continue
        assert 0<=float(row['process_state'])-float(row['epoch'])<=.5 and abs(float(row['witness'])-float(row['epoch']))<=.0250001
        assert abs(float(row['sigma_rot'])-.2)<1e-12 and abs(float(row['sigma_pos'])-.5)<1e-12
        got=np.array([float(row[k]) for k in ('zx','zy','zz')]);v=B[:3,:3].T@(np.array(x['position_m'])-B[:3,3]);assert np.max(abs(got-v))<1e-7
    inn=csvrows(d/'map_prior_innovation.csv')
    assert len(inn)==counts['submit']+counts['innovation'] and sum(int(x['pass']) for x in inn)==counts['submit']
    assert all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in inn)
    # Prior audit implementations are reused on read-only symlinks in a separate scratch dir.
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)
        for k in ('run','fixed-binding.json','schedule-mode.json'):(p/k).symlink_to((arm/k).resolve(),target_is_directory=k=='run')
        fb=feedback_audit(p)
        sch=schedule_audit(p,rows,P['bootstrap_ns'],ab['MapAbsolute'])
    times=[P['bootstrap_ns'],*ab['MapAbsolute'],q[I]['header_ns'][-1]]
    f.update(stage='Map-4M-map-mechanism',map_factors=f['map_buffered'],map_published=len(pub),expected_scans=len(ro),
       producer_dispositions=dict(C.Counter(x['reason'] for x in rows)),geometry_dispositions=dict(C.Counter(x['geometry']['reason'] for x in rows if 'geometry' in x)),
       map_event_counts=dict(counts),map_innovation_position_m=stats([float(x['position_m']) for x in inn]),map_innovation_rotation_rad=stats([float(x['rotation_rad']) for x in inn]),
       graph_coverage=f['map_buffered']/len(ro),coverage_screen_pass=f['map_buffered']>=.75*len(ro) and f['map_buffered']>=.9*len(pub),
       max_edge_inclusive_map_outage_s=float(max(np.diff(times))/1e9),last_map_outage_s=(times[-1]-times[-2])/1e9,
       compute_ms=stats([x['compute_ms'] for x in rows if 'compute_ms' in x]),source_age_ms=stats([x['source_age_ms'] for x in rows if 'source_age_ms'in x]),
       feedback_audit=fb,schedule_audit=sch,gnss_absent=True,one_time_reference_derived_prior=True,reference_trajectory_absent=True,
       anchor_W=W.tolist(),map_mechanism_pass=f['map_buffered']>0,formal_accuracy=False,promotion=False)
    write(out/'report.json',f);print(json.dumps({k:v for k,v in f.items() if k!='anchor_W'},indent=2))
    assert f['map_mechanism_pass'];return f,ab
def pair(hroot,mroot,out,hreport=None,mreport=None):
    h,m=hroot/'arm',mroot/'arm';q=read(h/'input.json');r=read(m/'bag-input.json')
    assert sha(h/'shared-tape.json')==sha(m/'shared-tape.json')
    assert all(q[k]==r[k] for k in (I,L)) and sha(h/'core.yaml')==sha(m/'core.yaml')
    assert all(read(root/'runtime-before/runtime-binaries.json')==read(root/'runtime-after/runtime-binaries.json') for root in (hroot,mroot))
    assert read(hroot/'runtime-before/runtime-binaries.json')==read(mroot/'runtime-before/runtime-binaries.json')
    assert sha(h/'run/imu_received_ns.txt')==sha(m/'run/imu_received_ns.txt')
    assert np.array_equal(traj(h/'run/lio_local.tum'),traj(m/'run/lio_local.tum'))
    hcfg=yaml.safe_load((h/'adapter.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter'];assert not hcfg['enable_map'] and not hcfg['enable_gnss']
    out.mkdir(parents=True,exist_ok=True)
    H=audit_h(h,out/'H-accounting',strict=False);_,hf,ha=check_run(h,q);M,ma=map_run(m,out/'M-accounting')
    # Receipt timestamps differ at submicrosecond scale only; compare original header roster sets.
    Lh=ha['LioAbsolute'];Lm=ma['LioAbsolute']
    both=sorted(set(Lh)&set(Lm));assert len(both)>0
    # Distinct runner scheduling can change only explicitly accounted pre-state epochs.
    def source_epochs(v):
        t=q[L]['header_ns'];return {min((t[i] for i in (bisect.bisect_left(t,x)-1,bisect.bisect_left(t,x)) if 0<=i<len(t)),key=lambda z:abs(z-x)) for x in v}
    sh,sm=source_epochs(Lh),source_epochs(Lm);only=sh^sm;fh=max(hf['first_graph_output_ns'],M['first_graph_output_ns'])
    assert all(t<fh for t in only),(len(only),min(only,default=0),fh)
    # Reference-free comparison in both estimator worlds relative to the same anchor epoch.
    b=read(m/'anchor-plan.json')['bootstrap_ns']*1e-9
    def rel(path,target):
        a=traj(path);i=np.searchsorted(a[:,0],target);assert 0<i<len(a) and a[i,0]-a[i-1,0]<.1
        frac=(target-a[i-1,0])/(a[i,0]-a[i-1,0])
        R=Slerp([0,1],Rotation.from_quat(a[i-1:i+1,4:]))([frac]).as_matrix()[0]
        p=(1-frac)*a[i-1,1:4]+frac*a[i,1:4]
        return a[:,0],(a[:,1:4]-p)@R
    th,x=rel(h/'run/hf_local.tum',b);tm,y=rel(m/'run/hf_local.tum',b)
    keep=(th>=b)&(th>=tm[0])&(th<=tm[-1]);t=th[keep];v=np.column_stack([np.interp(t,tm,y[:,i]) for i in range(3)])
    assert len(t)>1000;d=np.linalg.norm(x[keep]-v,axis=1)
    rep=dict(stage='Map-4M-HM-mechanism-pair',same_shared_tape=True,same_IMU_LIO_CDR_receipts=True,same_actual_IMU_LIO_callbacks=True,unchanged_binary=True,
      H_lio_buffered=hf['lio_buffered'],M_lio_buffered=M['lio_buffered'],H_strict_gate=H['original_strict_gate_pass'],M_strict_gate=M['strict_association_gate_pass'],
      identical_buffered_LIO_source_epochs=sh==sm,pre_state_only_factor_set_difference=len(only),H_rejected=hf['rejected'],M_rejected=M['rejected'],map_factors=M['map_factors'],
      GNSS_factors=0,post_anchor_relative_common_samples=len(t),relative_trajectory_difference_rms_m=float(np.sqrt(np.mean(d*d))),relative_trajectory_difference_max_m=float(d.max()),
      map_coverage=M['graph_coverage'],max_map_outage_s=M['max_edge_inclusive_map_outage_s'],H_hf_gap_s=H['hf_max_output_gap_s'],M_hf_gap_s=M['hf_max_output_gap_s'],
      mechanism_pair_pass=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',rep);print(json.dumps(rep,indent=2));return rep
def historical(shared,full,warm,m,out):
    out.mkdir(parents=True,exist_ok=True);boot_audit(shared)
    assert all(sha(x/'arm/shared-tape.json')==sha(shared/'shared-tape.json') for x in (full,warm,m))
    for n,p in [('full',full),('warmup',warm)]:
        assert read(p/'arm/input.json')==read(shared/n/'input.json')
    H=audit_h(full/'arm',out/'full-H',strict=False);assert H['original_strict_gate_pass']
    P=pair(warm,m,out/'pair')
    assert not P['H_strict_gate'] and not P['M_strict_gate'] and P['identical_buffered_LIO_source_epochs']
    write(out/'closeout.json',dict(stage='Map-4M-Map4L-closeout',Map4L_strict_failures_preserved=True,full_H=H,warmup_pair=P,formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'historical':historical,'pair':pair,'map':map_run}[mode](*map(Path,a))
