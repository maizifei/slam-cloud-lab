"""Actual case-matched Campus09 static-suffix vs same delayed anchor full control."""
import sys,collections,json,shutil
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(H));import static_probe as st
sys.path.insert(0,str(U/'map5aq'));import map_arm as ma
ak=ma.ak;p=ma.p;old=ma.old;a=ma.a;R=st.R
I,L,G,A,M=ma.I,ma.L,ma.G,ma.A,ma.M
def writebag(out,data,topics):
 import rosbag2_py as rb
 if (out/'bag').exists():shutil.rmtree(out/'bag')
 (out/'qos.yaml').write_text(yaml.safe_dump({n:dict(history='keep_last',depth=512 if n==I else 100,reliability='reliable',durability='volatile') for n in topics}))
 w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
 for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
 for n,t,z in data:w.write(n,z,t)
 del w
 assert list(p.rows(out/'bag'))==data
 q=p.fingerprint(data);p.write(out/'input.json',q);return q
def prep(arm,source,match,base,out):
 from nav_msgs.msg import Odometry
 from rclpy.serialization import deserialize_message
 seq='campus_day_fwd_09';assert arm in ('H-restart','M-restart','M-full-delayed')
 st.lock('map5AK-MAG4D-'+seq+'-H',base);st.lock('map5AN-MAG4D-'+seq+'-motion-match',match)
 quiet=st.quiet(source);e=quiet['earliest_qualified'];assert e and e['start_s']==14.
 ak['prep']('MAG4D',seq,'H',source,out)
 q=p.read(out/'input.json');assert q==p.read(base/'arm/input.json')
 raw=list(p.rows(out/'bag'));cut=quiet['first_imu_ns']+round(e['start_s']*1e9)
 first=next((p.epoch(z),t) for n,t,z in raw if n==I and p.epoch(z)>=cut)
 suffix=[x for x in raw if p.epoch(x[2])>=first[0] and x[1]>=first[1]]
 retain=raw if arm=='M-full-delayed' else suffix
 original=p.fingerprint(raw);shared=p.fingerprint(retain)
 assert len(suffix)<len(raw) and all(shared[n]['header_ns']==[p.epoch(z) for k,t,z in retain if k==n] for n in (I,L))
 p.write(out/'expected-shared.json',shared);p.write(out/'static-window.json',quiet)
 z=p.read(out/'source-plan.json');z.update(candidate=arm,full_sensor_fingerprints=p.compact(original),shared_fingerprints=p.compact(shared),start_ns=first[0] if arm!='M-full-delayed' else original[I]['header_ns'][0],static_window_start_ns=first[0],selected_LIO_count=shared[L]['count'],imu_count=shared[I]['count'],source_suffix_only=arm!='M-full-delayed',same_CDR_no_modification=True)
 p.write(out/'source-plan.json',z)
 if arm=='H-restart':
  writebag(out,retain,[I,L]);return
 r=p.read(match/'report.json');assert r['stage']=='completed' and r['causal_summary'][1]['rate']>=.9 and r['after_anchor_reference_not_used_for_seeds']
 rows=[x for x in p.read(match/'rows.json') if x['association'].get('state_ns',0)>=first[0]+1500000000]
 ticks=[(p.epoch(z),t) for n,t,z in suffix if n==I];lio={p.epoch(z):t for n,t,z in suffix if n==L}
 boot,(approval,delivery),witness,selected,reasons=old.schedule(rows,ticks,lio,True)
 assert boot['index']==7 and [x['index'] for x in witness]==[4,5,6] and len(selected)==212
 ts=boot['source_ns'];ids=[f"split:{x['source_ns']}" for x in witness]
 f=out/'adapter.yaml';cfg=yaml.safe_load(f.read_text());prm=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
 prm.update(enable_gnss=False,enable_map=True,map_fixture_only=False,map_recorded_prior_only=True,joint_map_enu_mode='off',map_anchor_mode='dataset_diagnostic',map_anchor_boot_ns=ts,map_anchor_approval_ns=approval,map_anchor_asset_sha256=r['source_map_sha256'],map_anchor_seed_id=f'past-match-diagnostic:{ts}',map_anchor_validation_ids=ids,map_b1_report_sha256=R.sha(match/'report.json'))
 maps=[];mr=[]
 def enc(x,cov):
  T=np.array(x['T']);pos=T[:3,3].tolist();ori=Rotation.from_matrix(T[:3,:3]).as_quat().tolist();z=old.cdr.encode(x['source_ns'],pos,ori,cov)
  msg=deserialize_message(z,Odometry);assert msg.header.frame_id=='prior_map' and msg.child_frame_id=='imu' and p.epoch(z)==x['source_ns'];return z,pos,ori
 z,_,_=enc(boot,[0.]*36);maps.append((A,delivery,z))
 for x in selected:
  z,pos,ori=enc(x,old.cdr.COV);maps.append((M,x['delivery_ns'],z));mr.append(dict(source_ns=x['source_ns'],delivery_ns=x['delivery_ns'],record=dict(measurement=dict(position_m=pos,orientation_xyzw=ori))))
 br=dict(T_map_imu_at_bootstrap=boot['T'],source_ns=ts,validation_ids=ids,reference_assisted_upstream=True,physical_frame_not_certified=True)
 plan=dict(dataset='MAG4D',sequence=seq,arm=arm,bootstrap_ns=ts,approval_ns=approval,approval_delivery_ns=delivery,clean_map_count=len(mr),dispositions=reasons,witness_indices=[x['index'] for x in witness],anchor_index=boot['index'],scheduled_indices=[x['index'] for x in selected],static_window_start_ns=first[0],same_boot_and_map_observations_between_M_arms=True,formal_accuracy=False,promotion=False)
 p.write(out/'schedule.json',dict(anchor=boot,witnesses=witness,observations=selected));p.write(out/'source.json',dict(arm='M050',source_bootstrap=br,map_rows=mr));p.write(out/'plan.json',plan)
 f.write_text(yaml.safe_dump(cfg));topics=[I,L,A,M];data=sorted(retain+maps,key=lambda x:(x[1],topics.index(x[0])));new=writebag(out,data,topics);assert all(new[n]==shared[n] for n in shared)
 print(json.dumps(plan),flush=True)
def audit(arm,out,base):
 if arm=='H-restart':
  ak['audit'](out);return
 d=out/'run';q=p.read(out/'input.json');src=p.read(out/'source.json');plan=p.read(out/'plan.json');s=p.read(d/'adapter_summary.json');ex=p.read(out/'execution.json')
 assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive'] and p.fingerprint(p.rows(out/'bag'))==q
 assert a.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'];assert not s['heading_locked'] and G not in q and not(d/'gnss_received_ns.txt').exists() and s['lio_pending_at_shutdown']==0
 lio=a.track(d/'lio_local.tum');tr=a.track(d/'hf_local.tum');assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
 by,bad,mx=a.factor(d,s);assert not by['GNSS_fixed'] and all(x['factor']=='LioAbsolute' for x in bad)
 T,accepted,events,stats=old.full.map_audit(out,s,by,src,plan)
 assert all(q[n]==p.read(out/'expected-shared.json')[n] for n in (I,L))
 gap=float(np.max(np.diff(tr[:,0])));step=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1)))
 r=dict(stage='completed',sequence=plan['sequence'],arm=plan['arm'],actual_factors={k:len(v) for k,v in by.items()},association_rejections=bad,association_max_s=mx,summary=s,exact_shared_sensor_CDR=True,map_events=events,map_stats=stats,actual_T_map_HF_world=T.tolist(),plan=plan,continuity_gate=bool(gap<=1 and step<=2),max_gap_s=gap,max_step_m=step,map_graph_positive=bool(accepted),formal_accuracy=False,promotion=False)
 p.write(out/'report.json',r);print(json.dumps(r,allow_nan=False),flush=True)
 # A fully audited zero-admission result is a diagnostic negative, not a success claim.
if __name__=='__main__':
 mode,arm,*args=sys.argv[1:]
 if mode=='prep':prep(arm,*map(Path,args))
 else:audit(arm,*map(Path,args))
