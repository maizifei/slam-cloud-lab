"""One native Seq2 observation tape; H/G differ only by measured fixed GNSS.
Reconstituted ROS CDR, raw six-axis IMU and LIO epochs/values preserved.
No map/anchor, reference, synthetic tail, online accuracy or promotion."""
import sys,csv,collections,shutil,hashlib,inspect,os
from pathlib import Path
from decimal import Decimal
import numpy as np,yaml
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import load_track,sidecar,NS
from geom_assets import verify_tape,sha
from contracts import read,write
sys.path.insert(0,str(H.parent/'map1c3b2'))
import plan as p
I,L,G=p.IMU,p.LIO,p.GNSS
TOPICS={'H':(I,L),'G-native':(I,L,G)}
TYPES={I:'sensor_msgs/msg/Imu',L:'nav_msgs/msg/Odometry',G:'sensor_msgs/msg/NavSatFix'}
DELAY=50_000_000
def inputs(tape):
    m=verify_tape(tape,'stadtgarten_seq2');c=read(tape/'calibration.json')
    with (tape/'imu.csv').open() as f:
        rr=list(csv.DictReader(f))
    im=np.array([int(z['header_ns']) for z in rr],np.int64);rec=np.array([int(z['record_ns']) for z in rr],np.int64)
    val=np.array([[float(z[k]) for k in ('ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps')] for z in rr])
    assert len(im)==175191 and np.all(np.diff(im)>0) and np.array_equal(im,rec) and np.isfinite(val).all()
    t,P=load_track(tape/'local.txt');gt,v=sidecar(tape/'gnss_sidecar.txt');assert len(t)==8628 and np.all(np.diff(t)>0) and np.isfinite(P).all()
    norms=np.linalg.norm(P[:,3:],axis=1);assert np.max(abs(norms-1))<2e-4;P[:,3:]/=norms[:,None]
    fi=np.flatnonzero(v[:,3]==4);assert len(fi)==3541
    def sched(ts):
        js=np.searchsorted(im,ts+DELAY);ok=(ts>=im[0])&(js<len(im));ix=np.flatnonzero(ok);ds=im[js[ix]]
        assert np.all(ds>=ts[ix]+DELAY) and np.all(np.diff(ds)>0)
        return ix,ds
    li,ld=sched(t);gi,gd=sched(gt[fi]);gf=fi[gi]
    plan=dict(stage='Map-4T-Seq2-HG',tape_manifest_sha256=sha(tape/'source-manifest.json'),imu_csv_sha256=sha(tape/'imu.csv'),lio_sha256=sha(tape/'local.txt'),sidecar_sha256=sha(tape/'gnss_sidecar.txt'),imu_count=len(im),imu_first_ns=int(im[0]),imu_last_ns=int(im[-1]),imu_span_s=float((im[-1]-im[0])/NS),imu_max_gap_s=float(np.diff(im).max()/NS),lio_input=len(t),lio_delivered=len(li),lio_unscheduled_source_ns=[int(t[k]) for k in sorted(set(range(len(t)))-set(li))],fixed_input=len(fi),fixed_delivered=len(gf),fixed_unscheduled_ns=[int(gt[fi[k]]) for k in sorted(set(range(len(fi)))-set(gi))],lio_and_gnss_delivery_delay_ms=50,lio_delivery_max_ms=float(np.max(ld-t[li])/1e6),lio_source_epochs_with_less_than_80ms_real_tail=[int(e) for e in t[li] if int(im[-1])-int(e)<80_000_000],fixed_source_epochs_with_less_than_80ms_real_tail=[int(e) for e in gt[gf] if int(im[-1])-int(e)<80_000_000],gnss_delivery_max_ms=float(np.max(gd-gt[gf])/1e6),imu_scale=1.,lio_quaternion_normalization_max_norm_error=round(float(np.max(abs(norms-1))),10),raw_CDR_identity_claim=False,imu_six_axis_values_exact=True,orientation_not_available=True,gnss_covariance_assumed_m2=[.04,.04,.09],gnss_covariance_qualified=False,gnss_blt_std_not_covariance=True,original_receive_time_not_claimed=True,no_synthetic_tail=True,query_truth_read=False,formal_accuracy=False,promotion=False)
    return plan,c,im,val,t[li],P[li],ld,gt[gf],v[gf],gd
def stamp(m,t):
    m.header.stamp.sec=int(t//NS);m.header.stamp.nanosec=int(t%NS)
def prepare(tape,template,out):
    import rosbag2_py as rb
    from sensor_msgs.msg import Imu,NavSatFix
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    z,c,im,val,t,P,ld,gt,v,gd=inputs(tape)
    expected=read(H/'LOCAL_HG_PLAN.json');assert z==expected,(z,expected)
    def ser(m):
        b=serialize_message(m);assert deserialize_message(b,type(m))==m;return b
    raw=[]
    for ns,a in zip(im,val):
        m=Imu();stamp(m,ns);m.header.frame_id='imu';m.orientation_covariance[0]=-1.
        m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=map(float,a[:3]);m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=map(float,a[3:])
        raw.append((I,int(ns),ser(m)))
    for ns,x,d in zip(t,P,ld):
        m=Odometry();stamp(m,ns);m.header.frame_id='frontend_odom';m.child_frame_id='imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,x[:3]);m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,x[3:])
        raw.append((L,int(d),ser(m)))
    for ns,x,d in zip(gt,v,gd):
        m=NavSatFix();stamp(m,ns);m.header.frame_id='gnss_antenna';m.status.status=0;m.status.service=0
        m.latitude,m.longitude,m.altitude=map(float,x[:3]);m.position_covariance=[.04,0.,0.,0.,.04,0.,0.,0.,.09];m.position_covariance_type=2
        raw.append((G,int(d),ser(m)))
    allrows=sorted(raw,key=lambda x:(x[1],(I,L,G).index(x[0])));del raw
    cfg=yaml.safe_load((template/'arm/adapter.yaml').read_text());core=yaml.safe_load((template/'arm/core.yaml').read_text());assert not core['/rtk_hf_estimator']['ros__parameters']['sensor_params']['isImuAccInG']
    receipts={}
    for arm,topics in TOPICS.items():
        o=out/arm;o.mkdir(parents=True);bag=o/'bag';rows=[r for r in allrows if r[0] in topics]
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(bag),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for k in topics:w.create_topic(rb.TopicMetadata(id=0,name=k,type=TYPES[k],serialization_format='cdr'))
        for k,d,b in rows:w.write(k,b,d)
        del w
        q=p.fingerprint(p.rows(bag));assert list(p.rows(bag))==rows and q[I]['header_ns']==im.tolist() and q[L]['header_ns']==t.tolist()
        if G in q:assert q[G]['header_ns']==gt.tolist()
        receipts[arm]=p.compact(q);write(o/'input.json',q);write(o/'source.json',dict(arm=arm,map_rows=[],gnss_rows=int(len(gt)) if G in q else 0,promotion=False))
        write(o/'lio-roster.json',[dict(stamp_ns=int(n),normalized_pose=x.tolist()) for n,x in zip(t,P)]);write(o/'plan.json',z)
        a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter'];assert a['base']==c['t_imu_base_m'] and a['antenna']==c['t_imu_antenna_m']
        a.update(enable_gnss=G in q,enable_map=False,map_recorded_prior_only=False,map_fixture_only=False,joint_map_enu_mode='off',output_dir='REPLAY_OUTPUT_DIR')
        (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(template/'arm/core.yaml',o/'core.yaml')
        (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==I else 100,reliability='reliable',durability='volatile') for k in q}))
    for k in (I,L):assert receipts['H'][k]==receipts['G-native'][k]
    write(out/'prepare-report.json',dict(plan=z,bags=receipts,shared_imu_lio_exact=True,serialized_once=True,map_absent=True,reference_absent=True,core_sha256=sha(template/'arm/core.yaml'),formal_accuracy=False,promotion=False))
def replay(o):
    # Execute the previously validated one-times runner, changing ONLY duration bound.
    sys.path.insert(0,str(H.parent/'map1c3b3'))
    import full
    src=inspect.getsource(full.replay);needle='time.monotonic()-start<740';assert src.count(needle)==1
    exec(compile(src.replace(needle,'time.monotonic()-start<1200'),'<frozen full.replay + timeout>','exec'),full.__dict__)
    full.replay(o)
def ns(s):return int(Decimal(str(s))*NS)
def traj(path):
    a=np.loadtxt(path);assert a.ndim==2 and a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0) and np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1.))<1e-6
    return a
def audit(o,out):
    d=o/'run';q=read(o/'input.json');arm=read(o/'source.json')['arm'];s=read(d/'adapter_summary.json');z=read(o/'plan.json');assert set(q)==set(TOPICS[arm])
    im=[int(x) for x in (d/'imu_received_ns.txt').open()];assert im==q[I]['header_ns']
    lio=traj(d/'lio_local.tum');hf=traj(d/'hf_local.tum');opt=traj(d/'hf_optimized.tum');ro=read(o/'lio-roster.json');t=np.array(q[L]['header_ns'],np.int64)
    assert len(lio)==len(t)==s['lio_received']==len(ro) and np.max(abs(lio[:,0]*NS-t))<=1000 and np.max(abs(lio[:,1:]-np.array([x['normalized_pose'] for x in ro])))<2e-9
    assert [r['stamp_ns'] for r in ro]==t.tolist()
    assert all(s.get(k,0)==0 for k in ('map_seen','map_submitted','map_pending')) and not (d/'map_prior_received_ns.txt').exists() and not (d/'map_prior_anchor.csv').exists()
    ep=read(o/'endpoints.json');assert set(ep['absent'])=={'/map/fixture_pose','/map/prior_pose','/map/prior_anchor'}|({'/rtk/fixed'} if G not in q else set()) and ep['fused_enu_present']==(G in q)
    if G in q:assert [int(x) for x in (d/'gnss_received_ns.txt').open()]==q[G]['header_ns'] and s['gnss_seen']==q[G]['count']
    else:assert not (d/'gnss_received_ns.txt').exists() and all(s.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown')) and not s['heading_locked']
    ex=read(o/'execution.json');assert ex['player_exit']==0 and ex['estimator_exit']==0 and ex['estimator_alive']
    raw={};diag={};updates=0;allow={'LioAbsolute'}|({'GNSS_fixed'} if G in q else set())
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,e,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',');key=n,ns(e)
            assert n in allow and key not in raw and float(g)==.025 and int(ok) in (0,1)
            raw[key]=(ns(k),float(dt),bool(int(ok)))
        elif 'HF_DIAG_FACTOR,' in line:
            n,e,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',');key=n,ns(e)
            assert n in allow and key not in diag and status in ('buffered','association_rejected');diag[key]=(status,k,dt)
        elif 'HF_C3_UPDATE,' in line:updates+=1
    assert raw.keys()==diag.keys() and updates>0
    first=ns((d/'hf_local.tum').open().readline().split()[0]);factors={}
    for n,topic,count in [('LioAbsolute',L,'lio_submitted'),('GNSS_fixed',G,'gnss_submitted')]:
        if topic not in q:continue
        epochs=np.array(q[topic]['header_ns'],np.int64);hits=set();accepted=[];rejected=[]
        for (name,e),(k,dt,ok) in raw.items():
            if name!=n:continue
            j=int(np.searchsorted(epochs,e));i=min((a for a in (j-1,j) if 0<=a<len(epochs)),key=lambda a:abs(int(epochs[a])-e));assert abs(int(epochs[i])-e)<=1000 and i not in hits;hits.add(i)
            status,kk,dd=diag[name,e]
            if ok:assert status=='buffered' and abs(dt)<=.0250001 and abs(float(dd)-dt)<=1e-9 and ns(kk)==k;accepted.append(abs(dt))
            else:assert status=='association_rejected' and abs(dt)>.025 and kk==dd=='nan';rejected.append(dict(source_ns=int(epochs[i]),graph_key_ns=k,dt_s=dt,before_first_state=e<first))
        assert len(hits)==s[count],(n,len(hits),s[count])
        unseen=[int(epochs[i]) for i in range(len(epochs)) if i not in hits]
        factors[n]=dict(received=len(epochs),adapter_attempted=len(hits),actual_buffered=len(accepted),association_rejected=len(rejected),rejected=rejected,unattempted=len(unseen),unattempted_post_initial_state=sum(e>=first for e in unseen),unattempted_inside_initialized_and_real_tail=sum(first<=e<=int(im[-1])-80_000_000 for e in unseen),unattempted_near_real_tail=[e for e in unseen if e>int(im[-1])-80_000_000],max_accepted_association_s=max(accepted) if accepted else None)
    gap=float(np.diff(hf[:,0]).max());span=float(hf[-1,0]-hf[0,0]);l=factors['LioAbsolute'];local_ok=l['actual_buffered']>0 and l['unattempted_inside_initialized_and_real_tail']==0 and not any(not r['before_first_state'] for r in l['rejected']) and span>=z['imu_span_s']-5 and gap<=.2
    g=factors.get('GNSS_fixed',{});gnss_ok=G not in q or bool(g.get('actual_buffered',0)>0 and s['heading_locked'] and s['global_samples']>0 and not any(not r['before_first_state'] for r in g.get('rejected',[])))
    report=dict(stage='Map-4T-Seq2-HG',arm=arm,source_manifest_sha256=z['tape_manifest_sha256'],input_fingerprints=p.compact(q),exact_imu_lio_callbacks=True,exact_gnss_callbacks=G in q,actual_factors=factors,optimization_updates=updates,optimized_states=len(opt),hf_samples=len(hf),hf_span_s=span,hf_max_output_gap_s=gap,hf_max_position_step_m=float(np.linalg.norm(np.diff(hf[:,1:4],axis=0),axis=1).max()),lio_pending=s['lio_pending_at_shutdown'],summary=s,map_factors=0,heading_locked=s['heading_locked'],local_mechanism_pass=bool(local_ok),gnss_mechanism_pass=gnss_ok,formal_accuracy=False,promotion=False)
    write(out/'report.json',report)
    assert local_ok and gnss_ok,'mechanism gate failed: see preserved report'
def pair(prep,h,g,out):
    a=read(prep/'prepare-report.json');x=read(h/'report.json');y=read(g/'report.json')
    assert a['shared_imu_lio_exact'] and all(x['input_fingerprints'][k]==y['input_fingerprints'][k]==a['bags']['H'][k] for k in (I,L))
    assert x['arm']=='H' and y['arm']=='G-native' and x['map_factors']==y['map_factors']==0 and not x['heading_locked']
    write(out/'report.json',dict(stage='Map-4T-Seq2-HG-pair',same_serialized_IMU_LIO=True,H=x,G=y,mechanism_pass=x['local_mechanism_pass'] and y['local_mechanism_pass'] and y['gnss_mechanism_pass'],formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*args=sys.argv[1:];P=list(map(Path,args))
    if mode=='plan':write(P[1],inputs(P[0])[0])
    elif mode=='prepare':prepare(*P)
    elif mode=='replay':replay(*P)
    elif mode=='audit':audit(*P)
    elif mode=='pair':pair(*P)
    else:raise ValueError(mode)
