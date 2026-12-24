import sys,json,math
from pathlib import Path
import yaml,numpy as np
import replay_reliable as rel
from consumer_audit import need,digest,write,read
import replay_candidate as orig
import reference_audit as ref
seq,stage=sys.argv[1:]
out=Path('c6-replay');view=Path('c6-view')
lock=read(Path('v2/data/fpv2/c6-d1-locks.json'))['bags'][seq]
rr=dict(lidar_topic='/os_cloud_node/points',imu_topic='/os_cloud_node/imu/data_raw')
rr['delivery_counts']={k:next(t['count'] for t in lock['topics'] if t['topic']==rr[k+'_topic']) for k in ('lidar','imu')}
policies=('max_start','max_end')
if stage=='prepare':
    vals=rel.expected_stamps(view,rr)
    cfg=Path('consumer-source/src/super_lio/config/NTU.yaml')
    need(digest(cfg)=='77aae0b62f0b141e7ad1a40bbb52a846692ba05832387e71d1518d5634c4a96b','NTU lock')
    doc=yaml.safe_load(cfg.read_text());p=doc['/**']['ros__parameters']
    p.update({'lio.ros.lidar_topic':rr['lidar_topic'],'lio.ros.imu_topic':rr['imu_topic'],'lio.extrinsic.lidar_imu':[-.006253,.011775,-.007645,1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0],'lio.hash_map.hash_capacity':2000000,'lio.output.map':False,'lio.output.dense':False,'lio.sensor.replay_reliable':True})
    need(all(type(x) is float for x in p['lio.extrinsic.lidar_imu']),'extrinsic must be double array')
    out.mkdir(exist_ok=True)
    for k,v in vals.items():(out/f'expected_{k}.stamps').write_text(''.join(f'{t//10**9} {t%10**9}\n' for t in v))
    (out/'sensor_qos.yaml').write_text(yaml.safe_dump({rr[k+'_topic']:dict(history='keep_last',depth=n,reliability='reliable',durability='volatile') for k,n in [('lidar',20),('imu',500)]}))
    for policy in policies:
        d=out/policy;d.mkdir();p['lio.sensor.ouster_time_policy']=policy;(d/'super_lio.yaml').write_text(yaml.safe_dump(doc,sort_keys=False))
    write(out/'plan.json',dict(sequence=seq,expected={k:rel.seq_digest(v) for k,v in vals.items()},configs={k:digest(out/k/'super_lio.yaml') for k in policies},qos=digest(out/'sensor_qos.yaml'),candidate_extrinsic=True))
else:
    plan=read(out/'plan.json');vals={k:rel.read_stamps(out/f'expected_{k}.stamps')[0] for k in ('lidar','imu')}
    need(all(rel.seq_digest(v)==plan['expected'][k] for k,v in vals.items()),'expected lock')
    need(digest(out/'sensor_qos.yaml')==plan['qos'],'qos lock')
    arms={}
    duration=(vals['lidar'][-1]-vals['lidar'][0])/1e9
    for policy in policies:
        d=out/policy
        try:
            need(digest(d/'super_lio.yaml')==plan['configs'][policy],'config lock')
            codes=read(d/'runtime.json');graph=read(d/'startup_gate.json')
            arms[policy]=dict(runtime_pass=False,exit_codes=codes,startup_gate=graph)
            need(codes['pre_replay_live'],'estimator startup failed; inspect lio.log')
            need(codes['replay_exit']==0,'bag replay failed')
            scans=orig.SCAN.findall((d/'lio.log').read_text(errors='replace'))
            hdr=[];errors=0
            for name,h,s,e,l,m,n in scans:
                h,s,e,l,m=map(float,(h,s,e,l,m));hdr.append(h)
                errors+=int(name!=policy or int(n)<=0 or l>m+1e-8 or abs(s-(h-m if policy=='max_end' else h))>2e-6 or abs(e-(h if policy=='max_end' else h+m))>2e-6)
            timing=len(hdr)==len(vals['lidar']) and errors==0 and all(abs(h-t/1e9)<2e-6 for h,t in zip(hdr,vals['lidar']))
            delivery={k:rel.receipt(v,*rel.read_stamps(d/f'{k}.stamps')) for k,v in vals.items()}
            exact=all(a['exact_ordered_match'] for a in delivery.values()) and rel.qos_ok(graph,rr)
            arms[policy].update(delivery=delivery,scan_timing_pass=timing,scans=len(hdr))
            need(len((d/'trajectory.tum').read_text().splitlines())>1,'insufficient trajectory rows')
            t,p=ref.parse_tum((d/'trajectory.tum').read_bytes());dt=np.diff(t)/1e9;step=np.linalg.norm(np.diff(p,axis=0),axis=1);span=(t[-1]-t[0])/1e9;elapsed=codes['playback_elapsed_ns']/1e9
            good=bool(exact and timing and codes['replay_exit']==0 and codes['pre_replay_live'] and codes['post_replay_live'] and len(t)>=math.ceil(.95*len(vals['lidar'])) and span>=.95*duration and np.max(dt)<=1 and np.max(step)<=2 and .95*duration<=elapsed<=1.25*duration+15)
            arms[policy]=dict(runtime_pass=good,delivery=delivery,scan_timing_pass=timing,scans=len(hdr),timing_errors=errors,poses=len(t),span_s=float(span),max_gap_s=float(np.max(dt)),max_step_m=float(np.max(step)),path_length_m=float(np.sum(step)),elapsed_s=elapsed)
        except Exception as e:arms.setdefault(policy,{}).update(runtime_pass=False,error_type=type(e).__name__,error=str(e)[:200])
    good=all(a['runtime_pass'] for a in arms.values())
    q=dict(sequence=seq,qualification_pass=good,arms=arms,pair=rel.paired_trajectory(out/'max_start/trajectory.tum',out/'max_end/trajectory.tum') if good else None,header_origin_confirmed=False,independent_accuracy=False,executable=False)
    write(out/'qualification.json',q);print(json.dumps(q));need(good,'runtime gate')
