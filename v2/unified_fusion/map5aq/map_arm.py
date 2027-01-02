"""Exact native H inputs plus gated AN historical map poses; no GNSS/truth."""
import sys,collections,json,shutil
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from driver import ak,H,U
p=ak['p'];old=ak['old'];a=ak['a'];R=ak['receipt']
I,L,G=ak['I'],ak['L'],ak['G'];A,M=old.A,old.M
def lock(name,root):
 q=R.read(H/'INPUT_LOCK.json')[name];R.meta(q);R.tree(q,root)
def prep(seq,arm,source,match,base,out):
 import rosbag2_py as rb
 from nav_msgs.msg import Odometry
 from rclpy.serialization import deserialize_message
 assert arm in ('M','M-gap')
 lock('map5AK-MAG4D-'+seq+'-H',base);lock('map5AN-MAG4D-'+seq+'-motion-match',match)
 ak['prep']('MAG4D',seq,'H',source,out)
 q=p.read(out/'input.json');assert q==p.read(base/'arm/input.json') and R.sha(out/'core.yaml')==R.sha(base/'arm/core.yaml')
 raw=list(p.rows(out/'bag'));assert p.fingerprint(raw)==q;shutil.rmtree(out/'bag')
 f=out/'adapter.yaml';cfg=yaml.safe_load(f.read_text());prm=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
 oldcfg=yaml.safe_load((base/'arm/adapter.yaml').read_text());oldcfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=prm['output_dir'];assert cfg==oldcfg
 r=p.read(match/'report.json');assert r['stage']=='completed' and r['all_point_extrapolation_zero'] and r['causal_summary'][1]['rate']>=.9 and r['emitted_HF_factors']==0 and r['after_anchor_reference_not_used_for_seeds']
 nr=p.read(source/'native/report.json');assert r['native_lio_sha256']==nr['lio_sha256']
 rows=p.read(match/'rows.json');ticks=[(p.epoch(z),t) for n,t,z in raw if n==I];lio={p.epoch(z):t for n,t,z in raw if n==L}
 boot,(approval,delivery),witness,selected,reasons=old.schedule(rows,ticks,lio,True)
 ts=boot['source_ns'];ids=[f"split:{x['source_ns']}" for x in witness]
 # Same boot/witness in both arms; a pre-declared 60 s hole centered in
 # remaining replay interval, selected before any actual HF results.
 gap_start=(approval+ticks[-1][0])//2-30*10**9;gap_end=gap_start+60*10**9
 dropped=[x for x in selected if gap_start<=x['source_ns']<gap_end] if arm=='M-gap' else []
 if arm=='M-gap':
  assert len(dropped)>=8;selected=[x for x in selected if not gap_start<=x['source_ns']<gap_end]
 prm.update(enable_gnss=False,enable_map=True,map_fixture_only=False,map_recorded_prior_only=True,joint_map_enu_mode='off',map_anchor_mode='dataset_diagnostic',map_anchor_boot_ns=ts,map_anchor_approval_ns=approval,map_anchor_asset_sha256=r['source_map_sha256'],map_anchor_seed_id=f'past-match-diagnostic:{ts}',map_anchor_validation_ids=ids,map_b1_report_sha256=R.sha(match/'report.json'))
 maps=[];mr=[]
 def encode(x,cov):
  T=np.array(x['T']);pos=T[:3,3].tolist();ori=Rotation.from_matrix(T[:3,:3]).as_quat().tolist();z=old.cdr.encode(x['source_ns'],pos,ori,cov)
  msg=deserialize_message(z,Odometry);assert msg.header.frame_id=='prior_map' and msg.child_frame_id=='imu' and p.epoch(z)==x['source_ns']
  return z,pos,ori
 z,_,_=encode(boot,[0.]*36);maps.append((A,delivery,z))
 for x in selected:
  z,pos,ori=encode(x,old.cdr.COV);maps.append((M,x['delivery_ns'],z));mr.append(dict(source_ns=x['source_ns'],delivery_ns=x['delivery_ns'],record=dict(measurement=dict(position_m=pos,orientation_xyzw=ori))))
 br=dict(T_map_imu_at_bootstrap=boot['T'],source_ns=ts,validation_ids=ids,reference_assisted_upstream=True,physical_frame_not_certified=True)
 plan=dict(dataset='MAG4D',sequence=seq,arm=arm,bootstrap_ns=ts,approval_ns=approval,approval_delivery_ns=delivery,clean_map_count=len(mr),dispositions=reasons,witness_indices=[x['index'] for x in witness],anchor_index=boot['index'],scheduled_indices=[x['index'] for x in selected],max_delivery_lag_s=max((x['delivery_ns']-x['source_ns'])*1e-9 for x in selected),gap_start_ns=gap_start,gap_end_ns=gap_end,removed_map_observations=len(dropped),real_time_matcher_latency_certified=False,provisional_covariance=True,formal_accuracy=False,promotion=False)
 p.write(out/'schedule.json',dict(anchor=boot,witnesses=witness,observations=selected,withheld=dropped));p.write(out/'source.json',dict(arm='M050',source_bootstrap=br,map_rows=mr));p.write(out/'plan.json',plan)
 f.write_text(yaml.safe_dump(cfg));topics=[I,L,A,M];(out/'qos.yaml').write_text(yaml.safe_dump({n:dict(history='keep_last',depth=512 if n==I else 100,reliability='reliable',durability='volatile') for n in topics}))
 data=sorted(raw+maps,key=lambda x:(x[1],topics.index(x[0])));w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
 for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
 for n,t,z in data:w.write(n,z,t)
 del w
 assert list(p.rows(out/'bag'))==data;new=p.fingerprint(data);assert all(new[n]==q[n] for n in q);p.write(out/'input.json',new)
 print(json.dumps(plan),flush=True)
def audit(out,base):
 d=out/'run';q=p.read(out/'input.json');src=p.read(out/'source.json');plan=p.read(out/'plan.json');s=p.read(d/'adapter_summary.json');ex=p.read(out/'execution.json')
 assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive'] and p.fingerprint(p.rows(out/'bag'))==q
 assert a.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'];assert not s['heading_locked'] and G not in q and not(d/'gnss_received_ns.txt').exists() and s['lio_pending_at_shutdown']==0
 lio=a.track(d/'lio_local.tum');tr=a.track(d/'hf_local.tum');assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
 by,bad,mx=a.factor(d,s);assert not by['GNSS_fixed'] and all(x['factor']=='LioAbsolute' for x in bad)
 T,accepted,events,stats=old.full.map_audit(out,s,by,src,plan)
 assert all(q[n]==p.read(base/'arm/input.json')[n] for n in (I,L));assert np.array_equal(lio,a.track(base/'arm/run/lio_local.tum'))
 gap=float(np.max(np.diff(tr[:,0])));step=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1)))
 r=dict(stage='completed',sequence=plan['sequence'],arm=plan['arm'],actual_factors={k:len(v) for k,v in by.items()},association_rejections=bad,association_max_s=mx,summary=s,exact_shared_sensor_CDR=True,map_events=events,map_stats=stats,actual_T_map_HF_world=T.tolist(),plan=plan,continuity_gate=bool(gap<=1 and step<=2),max_gap_s=gap,max_step_m=step,map_graph_positive=bool(accepted),formal_accuracy=False,promotion=False)
 p.write(out/'report.json',r);print(json.dumps(r,allow_nan=False),flush=True)
 assert accepted
if __name__=='__main__':
 mode,*args=sys.argv[1:]
 if mode=='prep':prep(*args[:2],*map(Path,args[2:]))
 elif mode=='audit':audit(*map(Path,args))
 else:raise ValueError(mode)
