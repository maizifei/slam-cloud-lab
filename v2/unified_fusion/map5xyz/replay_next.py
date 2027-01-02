"""Actual frozen-HF replays. Original CDR and baseline graph binary locked.
No GNSS relabeling, reference fitting, map factors or forced initialization."""
import collections as C,sys,json
from pathlib import Path
import numpy as np,yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5uv'))
import mag_gnss as mag
import audit_pair as a
old=mag.old;p=old.p
I,L,G=a.I,a.L,a.G
def lock(n,r):a.lock(n,r,H/'INPUT_LOCK.json')
def cfg(o):
    f=o/'adapter.yaml';q=yaml.safe_load(f.read_text());return f,q,q['/rtk_hf_estimator']['ros__parameters']['adapter']
def change(o,delta):
    f,q,b=cfg(o);b.update(delta);f.write_text(yaml.safe_dump(q))
def magprep(scene,src,base,failed,o):
    lock('map5V-MAG4D-'+scene+'-G-native-HF-stress',failed)
    mag.prepare(scene,src,base,o)
    assert p.read(o/'input.json')==p.read(failed/'arm/input.json')
    delta=dict(gnss_gate_profile='standalone_1hz',motion_heading_policy='covariance_weighted_v1',standalone_max_sigma_m=10.)
    change(o,delta);r=p.read(o/'source-plan.json');r.pop('recorded_2hz_profile_is_available_candidate_not_1Hz_certified');r.update(profile_delta=delta,identical_failed_V_sensor_tape=True);p.write(o/'source-plan.json',r)
def fpprep(case,src,g,o):
    a.lock('map5R-FPV2-G-native-HF-control',g,U/'map5st/INPUT_LOCK.json')
    old.control.prep('G-native',src,o)
    assert p.read(o/'input.json')==p.read(g/'arm/input.json') and a.R.sha(o/'core.yaml')==a.R.sha(g/'arm/core.yaml')
    spans={'span20':20.,'span40':40.,'span20-recovery':20.}
    delta=dict(min_span=spans[case],gnss_quality_mode='recovery' if case.endswith('recovery') else 'off')
    change(o,delta);r=p.read(o/'source-plan.json');r.update(profile_delta=delta,identical_R_G_sensor_tape=True);p.write(o/'source-plan.json',r)
def factor(d,s,standalone):
    labels=('LioAbsolute','GNSS_standalone' if standalone else 'GNSS_fixed','MapAbsolute')
    raw=C.Counter();buf=C.Counter();rej=C.Counter();rejbuf=C.Counter();bad=[];mx=C.defaultdict(float)
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            assert n in labels and float(g)==.025 and int(ok) in (0,1)
            if int(ok):
                assert abs(float(dt))<=.0250001;raw[n,a.us(t),a.us(k),a.us(dt)]+=1
            else:
                assert abs(float(dt))>.025;rej[n,a.us(t)]+=1;bad.append(dict(label=n,epoch=t,key=k,offset_s=float(dt)))
        elif 'HF_DIAG_FACTOR,' in line:
            n,t,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            assert n in labels
            if status=='buffered':
                assert abs(float(dt))<=.0250001;buf[n,a.us(t),a.us(k),a.us(dt)]+=1;mx[n]=max(mx[n],abs(float(dt)))
            else:
                assert status=='association_rejected' and k=='nan' and dt=='nan';rejbuf[n,a.us(t)]+=1
    assert raw==buf and rej==rejbuf,(raw.total(),buf.total(),rej.total(),rejbuf.total())
    counts={n:sum(v for k,v in buf.items() if k[0]==n) for n in labels}
    reject={n:sum(v for k,v in rej.items() if k[0]==n) for n in labels}
    for n,key in zip(labels,('lio_submitted','gnss_submitted','map_submitted')):
        assert counts[n]+reject[n]==s.get(key,0),(n,counts,reject,s)
        assert len({k[1] for k in buf if k[0]==n})==counts[n]
    assert counts['LioAbsolute']>0 and counts['MapAbsolute']==0
    return dict(buffered=counts,rejected=reject,rejection_events=bad,max_abs_association_s=dict(mx))
def audit(o,standalone):
    d=o/'run';s=p.read(d/'adapter_summary.json');q=p.read(o/'input.json');ex=p.read(o/'execution.json')
    assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive']
    assert p.fingerprint(p.rows(o/'bag'))==q
    assert a.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'] and a.nsrows(d/'gnss_received_ns.txt')==q[G]['header_ns']
    lio=a.track(d/'lio_local.tum');tr=a.track(d/'hf_local.tum')
    assert len(lio)==s['lio_received']==q[L]['count'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
    assert s['gnss_seen']==q[G]['count']==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic'))
    assert s['gnss_matched']<=s['gnss_admitted'] and s['lio_pending_at_shutdown']==0 and s['gnss_queue_drop']==0
    r=dict(stage='replay_completed',input_CDR_exact=True,summary=s,heading_alignment=(d/'heading_alignment.txt').read_text() if s['heading_locked'] else None,formal_accuracy=False,promotion=False,source_plan=p.read(o/'source-plan.json'),output_samples=len(tr),max_step_m=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1))),max_gap_s=float(np.max(np.diff(tr[:,0]))))
    if standalone:
        ss=a.rows(d/'standalone_startup.csv');ar=a.rows(d/'standalone_factor_admission.csv');dcs=C.Counter(x['decision'] for x in ar)
        assert len(ss)==s['standalone_lio_pregraph_rejected']
        assert all(float(x['delta_s'])>.025 and float(x['first_graph_state_t'])==s['standalone_first_graph_state_t'] for x in ss)
        assert len(ar)==s['standalone_factor_candidates']==dcs['submit']+dcs['sigma_rejected']
        assert dcs['sigma_rejected']==s['standalone_sigma_rejected'] and dcs['submit']==s['gnss_submitted']
        for x in ar:
            valid=all(np.isfinite(float(x[k])) and 0<float(x[k])<=10 for k in ('sx','sy','sz'))
            assert valid==(x['decision']=='submit')
        r.update(pregraph_lio_rejections=ss,sigma_decisions=dict(dcs))
    assert s['lio_received']-s['lio_submitted']-s.get('standalone_lio_pregraph_rejected',0)==2
    if (d/'gnss_quality.csv').exists():
        r['quality_decision_counts']=dict(C.Counter(x['reason'] for x in a.rows(d/'gnss_quality.csv')))
    if (d/'c1_gnss_pairs.csv').exists():
        r['pair_decision_counts']=dict(C.Counter(x['reason'] for x in a.rows(d/'c1_gnss_pairs.csv')))
    p.write(o/'report.json',r)
    r['factor_ledger']=factor(d,s,standalone)
    return r,tr,lio
def magcheck(scene,o,base):
    r,tr,lio=audit(o,True);h=a.track(base/'arm/run/hf_local.tum');assert np.array_equal(lio,a.track(base/'arm/run/lio_local.tum'))
    ix,jx=np.intersect1d(tr[:,0],h[:,0],return_indices=True)[1:];assert len(ix)>100
    r.update(stage='completed',scene=scene,common_H_G_epochs=len(ix),H_G_displacement_not_accuracy=a.metric(tr[ix,1:4]-h[jx,1:4]),actual_GNSS_admitted_to_graph=r['factor_ledger']['buffered']['GNSS_standalone']>0)
    p.write(o/'report.json',r);print(json.dumps(r),flush=True)
def score(tr,ht,gt,w):
    rep=a.read(w/'report.json');ws=a.read(w/'score-rows.json');T=np.array(rep['T_reference_H_world']);out=[]
    for row in ws:
        t=row['epoch_s'];h,b,v=(a.at(x,t) for x in (ht,gt,tr));assert all(x is not None for x in (h,b,v))
        ref=(T@h)[:3,3]-row['errors_xyz_m']['HF_H']
        assert np.linalg.norm((T@b)[:3,3]-ref-row['errors_xyz_m']['HF_G_native'])<1e-7
        out.append(dict(epoch_s=t,error=((T@v)[:3,3]-ref).tolist()))
    assert len(out)==rep['heldout_samples']
    return {k:a.metric([x['error'] for x in out if filt(x['epoch_s'])]) for k,filt in [('all',lambda t:True),('post_GNSS',lambda t:t>rep['GNSS_end_s']),('pre_GNSS',lambda t:t<=rep['GNSS_end_s'])]},out,rep['metrics']
def fpcheck(case,o,h,g,w):
    a.lock('map5R-FPV2-H-HF-control',h,U/'map5st/INPUT_LOCK.json');lock('map5W-FPV2-five-arm-reference-diagnostic',w)
    r,tr,lio=audit(o,False);ht=a.track(h/'arm/run/hf_local.tum');gt=a.track(g/'arm/run/hf_local.tum')
    assert np.array_equal(lio,a.track(h/'arm/run/lio_local.tum')) and np.array_equal(ht[:,0],tr[:,0])
    metrics,rows,base=score(tr,ht,gt,w)
    r.update(stage='completed',case=case,common_W_reference_metrics=metrics,unchanged_W_baselines=base,no_new_reference_fit=True,diagnostic_reference_only=True)
    p.write(o/'score-rows.json',rows);p.write(o/'report.json',r);print(json.dumps(r),flush=True)
if __name__=='__main__':
    mode,*z=sys.argv[1:]
    if mode=='replay':old.replay(Path(z[0]))
    else:globals()[mode](z[0],*map(Path,z[1:]))
