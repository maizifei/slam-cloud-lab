"""Read-only exact re-audit of S/T archived actual runs; no changed gates.
Count rejected associations explicitly and retain their source epochs.
"""
import collections as C,csv,json,math,sys,tempfile
from pathlib import Path
from decimal import Decimal
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt as R
def read(p):return R.read(p)
def write(p,z):R.write(p,z)
def lock(name,path,where=H/'INPUT_LOCK.json'):
    x=read(where)[name];R.meta(x);R.tree(x,path)
I,L,G,A,M='/livox/imu','/lio/odom','/rtk/fixed','/map/prior_anchor','/map/prior_pose'
EXPECTED={'campus':1772092980081955194,'circle':1770793180302524090}
def us(t):return round(Decimal(t)*10**6)
def rows(p):return list(csv.DictReader(p.open()))
def nsrows(p):return [int(x.strip()) for x in p.read_text().splitlines() if x.strip()]
def track(p):
    a=np.loadtxt(p);assert a.ndim==2 and a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    assert np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1))<1e-6
    return a
def pose(v):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();T[:3,3]=v[:3];return T
def csvpose(x):return pose([float(x[k]) for k in ('tx','ty','tz','qx','qy','qz','qw')])
def factor(d,s,scene=None):
    raw=C.Counter();buf=C.Counter();reject=C.Counter();rejected_buffer=C.Counter();rej_trace=[];mx=C.defaultdict(float)
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','GNSS_fixed','MapAbsolute') and float(g)==.025 and int(ok) in (0,1)
            if int(ok):
                assert abs(float(dt))<=.0250001;raw[n,us(t),us(k),us(dt)]+=1
            else:
                assert abs(float(dt))>.025;reject[n,us(t)]+=1
                rej_trace.append(dict(factor=n,source_ns=int(Decimal(t)*10**9),key_ns=int(Decimal(k)*10**9),offset_s=float(dt),unchanged_gate_s=float(g)))
        elif 'HF_DIAG_FACTOR,' in line:
            n,t,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','GNSS_fixed','MapAbsolute')
            if status=='buffered':
                assert abs(float(dt))<=.0250001;buf[n,us(t),us(k),us(dt)]+=1;mx[n]=max(mx[n],abs(float(dt)))
            else:
                assert status=='association_rejected' and k=='nan' and dt=='nan'
                # Every rejected graph record must correspond to raw association.
                rejected_buffer[n,us(t)]+=1
    assert raw==C.Counter({k:v for k,v in buf.items() if k[0]!='MapAbsolute'}) or raw==buf
    assert reject==rejected_buffer
    by={n:sorted(k[1] for k,v in buf.items() if k[0]==n for _ in range(v)) for n in ('LioAbsolute','GNSS_fixed','MapAbsolute')}
    for n,key in [('LioAbsolute','lio_submitted'),('GNSS_fixed','gnss_submitted'),('MapAbsolute','map_submitted')]:
        assert len(by[n])==len(set(by[n])) and len(by[n])+sum(v for k,v in reject.items() if k[0]==n)==s.get(key,0)
    if scene:
        lbad=[x for x in rej_trace if x['factor']=='LioAbsolute']
        assert len(lbad)==1 and abs(lbad[0]['source_ns']-EXPECTED[scene])<=1000
        assert lbad[0]['source_ns']<int(track(d/'hf_local.tum')[0,0]*1e9)
    return by,rej_trace,dict(mx)
def audit(arm,scene,with_map,allow_gnss=False):
    d=arm/'run';s=read(d/'adapter_summary.json');q=read(arm/'input.json');ex=read(arm/'execution.json')
    assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive']
    assert nsrows(d/'imu_received_ns.txt')==q[I]['header_ns']
    lio=track(d/'lio_local.tum');tr=track(d/'hf_local.tum')
    assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
    assert s['lio_pending_at_shutdown']==0 and s['lio_received']-s['lio_submitted']==2
    by,bad,mx=factor(d,s,scene)
    if allow_gnss:
        assert G in q and nsrows(d/'gnss_received_ns.txt')==q[G]['header_ns']
    else:
        assert G not in q and not s['heading_locked'] and not (d/'gnss_received_ns.txt').exists() and not by['GNSS_fixed']
        assert all(x['factor']=='LioAbsolute' for x in bad)
    out=dict(actual_factors={k:len(v) for k,v in by.items()},source_counts={k:v['count'] for k,v in q.items()},association_rejections=bad,association_max_s=mx,adapter_lio_submitted=s['lio_submitted'],unsubmitted_initial_lio=2,heading_locked=s['heading_locked'],span_s=float(tr[-1,0]-tr[0,0]),samples=len(tr),max_gap_s=float(np.max(np.diff(tr[:,0]))),max_step_m=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1))))
    T=None
    if with_map:
        plan=read(arm/'plan.json');src=read(arm/'source.json');a=rows(d/'map_prior_anchor.csv')
        assert [x['event'] for x in a]==['capture','received','bound'] and all(int(x['source_ns'])==plan['bootstrap_ns'] for x in a)
        w,m,T=map(csvpose,a);t=plan['bootstrap_ns']*1e-9
        assert float(a[0]['lo_s'])<=t<=float(a[0]['hi_s']) and float(a[0]['hi_s'])-float(a[0]['lo_s'])<=.075
        assert float(a[0]['state_s'])<plan['approval_ns']*1e-9 and abs(float(a[-1]['state_s'])-plan['approval_ns']*1e-9)<=.075
        assert np.max(abs(m-np.array(src['source_bootstrap']['T_map_imu_at_bootstrap'])))<1e-8 and np.max(abs(T@w-m))<1e-8
        assert nsrows(d/'map_prior_received_ns.txt')==q[M]['header_ns'] and s['map_pending']==0
        dec=rows(d/'map_prior_decisions.csv');inn=rows(d/'map_prior_innovation.csv');events=C.Counter(x['event'] for x in dec)
        assert len(dec)==s['map_seen']==plan['clean_map_count']==s['map_submitted']+s['map_rejected']
        assert events['nonmonotonic']==0
        assert all(abs(us(x['epoch'])-round(t/1000))<=1 for x,t in zip(dec,q[M]['header_ns']))
        accepted=[x for x in dec if x['event']=='submit'];assert len(accepted)==s['map_submitted']==len(by['MapAbsolute'])
        assert all(abs(a-b)<=1 for a,b in zip(by['MapAbsolute'],sorted(us(x['epoch']) for x in accepted)))
        source={round(int(x['source_ns'])/1000):x['record']['measurement']['position_m'] for x in src['map_rows']}
        for x in accepted:
            assert 0<=float(x['process_state'])-float(x['epoch'])<=.5 and abs(float(x['witness'])-float(x['epoch']))<=.0250001
            assert abs(float(x['sigma_rot'])-.2)<1e-12 and abs(float(x['sigma_pos'])-.5)<1e-12
            t=us(x['epoch']);k=next(k for k in (t,t-1,t+1) if k in source)
            expected=T[:3,:3].T@(np.array(source[k])-T[:3,3]);assert np.max(abs(expected-[float(x[a]) for a in ('zx','zy','zz')]))<1e-7
        assert len(inn)==events['submit']+events['innovation'] and sum(int(x['pass']) for x in inn)==events['submit']
        assert all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in inn)
        out.update(map_events=dict(events),map_innovation_pos_p95=float(np.percentile([float(x['position_m']) for x in inn],95)),T_map_world=T.tolist())
    else:
        assert not by['MapAbsolute'] and not (d/'map_prior_anchor.csv').exists()
    return out,tr,lio,T
def at(tr,t,limit=.15):
    j=int(np.searchsorted(tr[:,0],t))
    if j<len(tr) and tr[j,0]==t:return pose(tr[j,1:])
    if j==0 or j==len(tr) or max(t-tr[j-1,0],tr[j,0]-t)>limit:return None
    a=(t-tr[j-1,0])/(tr[j,0]-tr[j-1,0]);p=(1-a)*tr[j-1,1:4]+a*tr[j,1:4]
    T=np.eye(4);T[:3,:3]=Slerp([0.,1.],Rotation.from_quat(tr[j-1:j+1,4:]))([a]).as_matrix()[0];T[:3,3]=p;return T
def metric(v):
    a=np.array(v);return dict(n=len(a),rmse_m=float(np.sqrt(np.mean(np.sum(a*a,axis=1)))),horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(a[:,:2]**2,axis=1)))),vertical_rmse_m=float(np.sqrt(np.mean(a[:,2]**2))),p95_m=float(np.percentile(np.linalg.norm(a,axis=1),95)))
def mag(scene,h,m,out):
    out.mkdir(parents=True,exist_ok=True)
    for a,arm in [('H',h),('M',m)]:
        lock('map5S-MAG4D-'+scene+'-'+a+'-HF-map-diagnostic',arm)
        assert read(arm/'runtime-before/runtime-binaries.json')==read(arm/'runtime-after/runtime-binaries.json')
    h=h/'arm';m=m/'arm';qh=read(h/'input.json');qm=read(m/'input.json')
    assert all(qh[k]==qm[k] for k in (I,L)) and R.sha(h/'core.yaml')==R.sha(m/'core.yaml')
    ah,th,lh,_=audit(h,scene,False);am,tm,lm,T=audit(m,scene,True)
    assert ah['association_rejections']==am['association_rejections'] and np.array_equal(lh,lm)
    assert np.array_equal(th[:,0],tm[:,0])
    plan=read(m/'plan.json');src=read(m/'source.json');t0=plan['bootstrap_ns']*1e-9;Z=np.array(src['source_bootstrap']['T_map_imu_at_bootstrap'])
    B=Z@np.linalg.inv(at(lh,t0));diff=tm[:,1:4]-th[:,1:4];sel=th[:,0]>=plan['approval_ns']*1e-9
    result=dict(stage='paired_actual_graph_reaudit',parent_run=53224485110,scene=scene,exact_shared_sensor_CDR=True,H=ah,M=am,common_epochs=len(th),H_M_post_approval_displacement=metric(diff[sel]),unchanged_core_gate_s=.025,formal_accuracy=False,promotion=False)
    write(out/'report.json',result)
    # Official map-associated reference, evaluation only. Use the original
    # actual frozen anchor transforms for all post-init samples; no fitted GT.
    sys.path.insert(0,str(U/'map5h'));import seeded_match as sm
    origin=np.array([450700.,3951500.,100.]);E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412]
    with tempfile.TemporaryDirectory() as td:
        rt,rv,_=sm.fetch_reference('MAG4D-'+scene,Path(td),out)
        errors={k:[] for k in ('pure_LIO','HF_H','HF_M')};scored=[]
        for x in range(math.ceil(plan['approval_ns']/1e9),int(th[-1,0])+1):
            ref,_=sm.ref_pose(rt,rv,x*10**9,origin)
            vals=[at(v,x) for v in (lh,th,tm)]
            if ref is None or any(v is None for v in vals):continue
            es={k:((K@P@E)[:3,3]-ref[:3,3]).tolist() for k,K,P in zip(errors,(B,T,T),vals)}
            for k,v in es.items():errors[k].append(v)
            scored.append(dict(epoch_s=x,errors_xyz_m=es))
        assert len(scored)>100
        result.update(stage='completed',posthoc_map_related_reference_diagnostic={k:metric(v) for k,v in errors.items()},common_reference_samples=len(scored),evaluation_cadence_s=1,reference_used_for_upstream_seed=True,no_reference_fit_in_score=True,not_independent_accuracy=True)
        write(out/'score-rows.json',scored);write(out/'report.json',result)
    print(json.dumps(result),flush=True)
if __name__=='__main__':mag(sys.argv[1],*map(Path,sys.argv[2:]))
