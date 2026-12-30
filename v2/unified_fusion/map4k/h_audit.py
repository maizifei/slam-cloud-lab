"""Account for attempted versus actually buffered HF factors, including explicit
startup association rejections. Never relabel a failed strict gate as a pass."""
import collections,csv,json,sys
from decimal import Decimal
from pathlib import Path
import numpy as np
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def ns(s):return int(Decimal(str(s))*1_000_000_000)
def traj(p):
    a=np.loadtxt(p);assert a.ndim==2 and a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    assert np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1))<1e-6
    return a
def audit(arm,out,strict=False):
    d=arm/'run';q=read(arm/'input.json');p=read(arm/'source-plan.json');s=read(d/'adapter_summary.json')
    I='/livox/imu';L='/lio/odom';assert set(q)=={I,L}
    im=[int(x) for x in (d/'imu_received_ns.txt').open()];assert im==q[I]['header_ns'] and len(im)==p['raw_imu_count']
    lio=traj(d/'lio_local.tum');hf=traj(d/'hf_local.tum');opt=traj(d/'hf_optimized.tum')
    ro=read(arm/'lio-roster.json');assert len(ro)==len(lio)==s['lio_received']==q[L]['count']
    t=np.array(q[L]['header_ns'],np.int64)
    assert np.max(abs(lio[:,0]*1e9-t))<=1000
    assert np.max(abs(lio[:,1:]-np.array([r['normalized_pose'] for r in ro])))<2e-9
    assert [r['stamp_ns'] for r in ro]==q[L]['header_ns']
    assert all(s.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown','map_seen','map_submitted','map_pending','lio_pending_at_shutdown')) and not s['heading_locked']
    assert not (d/'gnss_received_ns.txt').exists() and not (d/'map_prior_received_ns.txt').exists() and not (d/'map_prior_anchor.csv').exists()
    ep=read(arm/'endpoints.json');assert set(ep['absent'])=={'/map/fixture_pose','/rtk/fixed','/map/prior_pose','/map/prior_anchor'} and not ep['fused_enu_present']
    ex=read(arm/'execution.json');assert ex['player_exit']==0 and ex['estimator_exit']==0 and ex['estimator_alive']
    raw={};records={};updates=0;last_update=None
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,t0,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            e=ns(t0);assert n=='LioAbsolute' and e not in raw and float(g)==.025 and int(ok) in (0,1)
            raw[e]=dict(epoch_ns=e,key_ns=ns(k),dt_s=float(dt),gate_s=float(g),accepted=bool(int(ok)))
        elif 'HF_DIAG_FACTOR,' in line:
            n,t0,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            e=ns(t0);assert n=='LioAbsolute' and e not in records and status in ('buffered','association_rejected')
            records[e]=(status,k,dt)
        elif 'HF_C3_UPDATE,' in line:
            updates+=1;last_update=line.split('HF_C3_UPDATE,',1)[1].strip()
    assert raw.keys()==records.keys() and len(raw)==s['lio_submitted'] and updates>0
    # Receipt timestamps from double serialization: compare to exact incoming
    # header epoch, without rewriting either timestamp.
    hits={};accepted=[];rejected=[]
    for e,x in raw.items():
        j=int(np.searchsorted(t,e));i=min((k for k in (j-1,j) if 0<=k<len(t)),key=lambda k:abs(int(t[k])-e))
        assert abs(int(t[i])-e)<=1000 and i not in hits;hits[i]=x
        status,k,dt=records[e]
        if x['accepted']:
            assert status=='buffered' and abs(x['dt_s'])<=.0250001 and abs(float(dt)-x['dt_s'])<=1e-9 and ns(k)==x['key_ns'];accepted.append(x)
        else:
            assert status=='association_rejected' and abs(x['dt_s'])>.025 and k==dt=='nan';rejected.append(x)
    first=ns((d/'hf_local.tum').open().readline().split()[0])
    unseen=[int(t[i]) for i in range(len(t)) if i not in hits]
    # No missing receipt at/after initial graph state. Explicitly account for
    # pre-initialization callbacks; do not claim adapter submission == graph admission.
    assert all(e<first for e in unseen)
    for x in rejected:x['before_first_state']=x['epoch_ns']<first;x['key_is_first_state']=abs(x['key_ns']-first)<=1000
    no_post_init_reject=all(x['before_first_state'] and x['key_is_first_state'] for x in rejected)
    duration=(im[-1]-im[0])/1e9;gap=float(np.diff(hf[:,0]).max());span=float(hf[-1,0]-hf[0,0])
    ok=bool(len(accepted)>0 and no_post_init_reject and span>=duration-5 and gap<=.2)
    result=dict(stage='Map-4K-D07-H-accounting',dataset='D07',original_strict_gate_pass=not rejected,
        mechanism_pass_startup_rejection_accounted=ok,imu_callbacks_exact=True,lio_callbacks_and_poses_exact=True,
        lio_received=len(t),adapter_attempted=len(raw),actual_buffered=len(accepted),association_rejected=len(rejected),
        rejected=rejected,pre_graph_unattempted_ns=unseen,first_graph_output_ns=first,all_after_initial_state_associated=no_post_init_reject,
        max_accepted_association_s=max(abs(x['dt_s']) for x in accepted),optimization_updates=updates,last_optimization_update_receipt=last_update,
        optimized_states=len(opt),hf_samples=len(hf),hf_span_s=span,hf_max_output_gap_s=gap,
        hf_max_position_step_m=float(np.linalg.norm(np.diff(hf[:,1:4],axis=0),axis=1).max()),
        raw_imu_span_s=duration,gnss_factors=0,map_factors=0,actual_runtime_exit=ex,formal_accuracy=False,promotion=False)
    out.mkdir(exist_ok=True,parents=True);write(out/'H-accounting.json',result);print(json.dumps(result,indent=2),flush=True)
    assert ok
    if strict:assert not rejected,"strict association rejected; preserve evidence"
    return result
if __name__=='__main__':audit(Path(sys.argv[1]),Path(sys.argv[2]),len(sys.argv)>3 and sys.argv[3]=='strict')
