"""Actual paired HF replay of accepted native tapes; same frozen runtime."""
import collections,sys,json
from pathlib import Path
import numpy as np,yaml
import tape
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5xyz'));import replay_next as prev
old=prev.old;p=prev.p;a=prev.a
sys.path.insert(0,str(U/'p3ar1'));import receipt
I,L,G=tape.I,tape.L,tape.G
def lock(name,root):
 q=receipt.read(H/'INPUT_LOCK.json')[name];receipt.meta(q);receipt.tree(q,root)
def prep(dataset,seq,mode,source,out):
 import rosbag2_py as rb
 out.mkdir(parents=True,exist_ok=True)
 mag=dataset=='MAG4D';name=('map5AJ' if mag else 'map5AFR1')+'-'+dataset+'-'+seq+'-native-LIO';lock(name,source)
 raw,gnss,z,dec=tape.load_plan(dataset,seq,mode,source)
 original=p.fingerprint(raw)
 prepared=[(n,r,old.relabel_odom(b) if n==L else b) for n,r,b in raw]
 shared=p.fingerprint(prepared)
 assert shared[I]==original[I] and shared[L]['header_ns']==original[L]['header_ns']
 data=sorted(prepared+gnss,key=lambda x:(x[1],(I,L,G).index(x[0])))
 q=p.fingerprint(data);assert all(q[n]==shared[n] for n in shared)
 cfg=yaml.safe_load((H/('mag_adapter.yaml' if mag else 'fpv2_adapter.yaml')).read_text());core=yaml.safe_load((H/('mag_core.yaml' if mag else 'fpv2_core.yaml')).read_text())
 prm=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
 prm.update(enable_gnss=mode!='H',enable_map=False,map_fixture_only=False,map_recorded_prior_only=False,joint_map_enu_mode='off',output_dir='REPLAY_OUTPUT_DIR')
 delta={}
 if mode=='G-wide':
  assert mag
  # Predeclared weak standalone stress arm, not promoted calibration.
  delta=dict(min_span=20.,min_samples=15,max_rmse=3.0)
  prm.update(delta)
 assert core['/rtk_hf_estimator']['ros__parameters']['sensor_params']['imuRate']==(200. if mag else 100.)
 (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));(out/'core.yaml').write_text(yaml.safe_dump(core))
 (out/'qos.yaml').write_text(yaml.safe_dump({n:dict(history='keep_last',depth=512 if n==I else 100,reliability='reliable',durability='volatile') for n in q}))
 writer=rb.SequentialWriter();writer.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
 for n,typ in [(I,'sensor_msgs/msg/Imu'),(L,'nav_msgs/msg/Odometry'),(G,'sensor_msgs/msg/NavSatFix')]:
  if n in q:writer.create_topic(rb.TopicMetadata(id=0,name=n,type=typ,serialization_format='cdr'))
 for n,t,b in data:writer.write(n,b,t)
 del writer
 assert list(p.rows(out/'bag'))==data
 p.write(out/'input.json',q);p.write(out/'source.json',dict(arm=mode,source_bootstrap=None,map_rows=[]))
 p.write(out/'source-plan.json',dict(**z,shared_fingerprints=p.compact(shared),original_LIO_fingerprint=p.compact(original)[L],LIO_frame_alias_and_bounded_quaternion_unit_normalization=True,started_with_frozen_template=True,profile_delta=delta,adapter_before_replay_sha256=receipt.sha(out/'adapter.yaml'),core_sha256=receipt.sha(out/'core.yaml')))
 p.write(out/'gnss-dispositions.json',dec)
 print(json.dumps(z,allow_nan=False),flush=True)
def replay(out):
 # Re-use the exact long-sequence replay lifecycle, graph/QoS gates, and bag
 # fingerprint readback. Matrix arm labels differ but no adapter binary change.
 q=p.read(out/'input.json');mode=p.read(out/'source.json')['arm'];old.f.TOPICS[mode]=list(q)
 old.replay(out)
def audit(out):
 q=p.read(out/'input.json');z=p.read(out/'source-plan.json');mode=z['mode'];mag=z['dataset']=='MAG4D';d=out/'run'
 s=p.read(d/'adapter_summary.json');ex=p.read(out/'execution.json')
 assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive']
 assert p.fingerprint(p.rows(out/'bag'))==q and a.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns']
 lio=a.track(d/'lio_local.tum');hf=a.track(d/'hf_local.tum')
 assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
 assert s.get('lio_pending_at_shutdown',0)==0 and s.get('gnss_queue_drop',0)==0
 if mode=='H':
  assert G not in q and not s['heading_locked'] and s.get('gnss_submitted',0)==0 and not(d/'gnss_received_ns.txt').exists()
 else:
  assert a.nsrows(d/'gnss_received_ns.txt')==q[G]['header_ns']
  assert s['gnss_seen']==q[G]['count']==sum(s.get(k,0) for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic'))
  assert s['gnss_matched']<=s['gnss_admitted']
 ledger=prev.factor(d,s,mag)
 label='GNSS_standalone' if mag else 'GNSS_fixed'
 assert ledger['buffered']['MapAbsolute']==0 and not(d/'map_prior_received_ns.txt').exists()
 if mode=='H':assert ledger['buffered'][label]==0
 counts={}
 for file in ('gnss_quality.csv','c1_gnss_pairs.csv','standalone_factor_admission.csv'):
  if (d/file).exists():
   rows=a.rows(d/file);counts[file]=dict(collections.Counter(x.get('reason',x.get('decision','unknown')) for x in rows))
 maxgap=float(np.max(np.diff(hf[:,0])));maxstep=float(np.max(np.linalg.norm(np.diff(hf[:,1:4],axis=0),axis=1)))
 r=dict(stage='completed',dataset=z['dataset'],sequence=z['sequence'],mode=mode,summary=s,actual_GNSS_factors=ledger['buffered'][label],factor_ledger=ledger,exact_input_delivery=True,source_plan=z,heading_alignment=(d/'heading_alignment.txt').read_text() if s['heading_locked'] else None,output_samples=len(hf),output_span_s=float(hf[-1,0]-hf[0,0]),max_gap_s=maxgap,max_step_m=maxstep,quality_decisions=counts,continuity_gate=bool(maxgap<=1 and maxstep<=2),gnss_graph_gate=bool(mode=='H' or (s['heading_locked'] and ledger['buffered'][label]>0)),formal_accuracy=False,promotion=False)
 p.write(out/'report.json',r);print(json.dumps(r,allow_nan=False),flush=True)
if __name__=='__main__':
 mode,*args=sys.argv[1:]
 if mode=='prep':prep(*args[:3],*map(Path,args[3:]))
 else:globals()[mode](Path(args[0]))
