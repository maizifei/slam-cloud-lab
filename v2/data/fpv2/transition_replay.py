"""C4-B bounded LIO-only discriminator on candidate transition bundle."""
import argparse,sqlite3
from pathlib import Path
import yaml
import replay_candidate as orig
import replay_reliable as rel
from consumer_audit import read,write,need,digest,calibration,stamp
from transition_normalize import REQ,validate
def check(view,norm,r):
    q=read(norm/'qualification.json');c=read(norm/'conversion.json');m=read(view/'input-manifest.json')
    need(q['normalization_pass'] and q['reference_isolation_pass'] and q['counts']==r['counts'] and c['semantic_readback_equal'] and c['source_ordered_sha256']==c['readback_ordered_sha256'],'normalization gate')
    need(m['contract_key']==q['contract_key'] and m['sequence']==r['sequence'] and set(m['topic_inventory'])==set(r['counts']),'input contract')
    need(set(x.name for x in view.iterdir())=={'sensors','calibration.json','input-manifest.json'},'unexpected view')
    for name,h in m['files'].items():need(digest(view/name)==h,'file digest')
    return m
def prefix(view,r):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2,Imu
    dbs=list((view/'sensors').glob('*.db3'));need(len(dbs)==1,'single DB')
    names={r['roles']['imu']:('imu',Imu),r['roles']['lidar']:('lidar',PointCloud2)};vals={'imu':[],'lidar':[]}
    with sqlite3.connect(dbs[0].resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        start=con.execute('select min(timestamp) from messages').fetchone()[0];end=start+r['duration_s']*10**9
        need(con.execute('select count(*) from messages where timestamp=?',(end,)).fetchone()[0]==0,'ambiguous boundary')
        for name,blob in con.execute('select topics.name,messages.data from messages join topics on messages.topic_id=topics.id where topics.name in (?,?) and messages.timestamp<? order by messages.timestamp,messages.id',(*names,end)):
            k,typ=names[name];vals[k].append(stamp(deserialize_message(blob,typ)))
    need(550<=len(vals['lidar'])<=650 and 5500<=len(vals['imu'])<=6500 and all(all(a<b for a,b in zip(v,v[1:])) for v in vals.values()),'prefix count or monotonicity')
    return vals,start,end
def prepare(view,norm,src,out,r):
    m=check(view,norm,r);cal=calibration(read(view/'calibration.json'))
    cfg=src/'src/super_lio/config/NTU.yaml';need(digest(cfg)==r['ntu_config_sha256'],'NTU config lock')
    doc=yaml.safe_load(cfg.read_text());p=doc['/**']['ros__parameters'];need((p['lio.sensor.lidar_type'],p['lio.sensor.filter_rate'],p['lio.sensor.blind'],p['lio.sensor.maxrange'])==(7,3,2,150),'NTU params')
    p.update({'lio.ros.lidar_topic':r['roles']['lidar'],'lio.ros.imu_topic':r['roles']['imu'],'lio.extrinsic.lidar_imu':cal['consumer_T_I_L_translation_m']+cal['consumer_T_I_L_rotation_row_major'],'lio.hash_map.hash_capacity':2000000,'lio.output.map':False,'lio.output.dense':False,'lio.sensor.replay_reliable':True})
    vals,start,end=prefix(view,r);out.mkdir(parents=True,exist_ok=True)
    for k,v in vals.items():(out/f'expected_{k}.stamps').write_text(''.join(f'{t//10**9} {t%10**9}\n' for t in v))
    qos={r['roles'][k]:dict(history='keep_last',depth=n,reliability='reliable',durability='volatile') for k,n in (('lidar',20),('imu',500))}
    (out/'sensor_qos.yaml').write_text(yaml.safe_dump(qos))
    for policy in r['policies']:
        d=out/policy;d.mkdir();p['lio.sensor.ouster_time_policy']=policy;(d/'super_lio.yaml').write_text(yaml.safe_dump(doc,sort_keys=False))
    write(out/'resolved-plan.json',dict(request=r,input_manifest=m,calibration=cal,start_record_ns=str(start),end_record_ns=str(end),expected_delivery={k:dict(count=len(v),sha256=rel.seq_digest(v)) for k,v in vals.items()},configs={k:digest(out/k/'super_lio.yaml') for k in r['policies']},qos_sha256=digest(out/'sensor_qos.yaml'),scope='first 60s; no GNSS, HF, reference input or precision'))
def evaluate(view,norm,out,r):
    m=check(view,norm,r);plan=read(out/'resolved-plan.json');need(m==plan['input_manifest'] and digest(out/'sensor_qos.yaml')==plan['qos_sha256'],'input or QoS mutation')
    vals={}
    for k,v in plan['expected_delivery'].items():
        t,bad=rel.read_stamps(out/f'expected_{k}.stamps');need(not bad and len(t)==v['count'] and rel.seq_digest(t)==v['sha256'],'expected receipt mismatch');vals[k]=t
    rr=dict(r,lidar_topic=r['roles']['lidar'],imu_topic=r['roles']['imu'],min_received_scans=len(vals['lidar']),min_poses=int(.9*len(vals['lidar'])),min_span_s=52,max_pose_gap_s=1.,max_step_m=2.)
    arms={}
    for k in r['policies']:
        d=out/k;need(digest(d/'super_lio.yaml')==plan['configs'][k],'config changed')
        metric=orig.metrics(d,k,rr);a={n:rel.receipt(v,*rel.read_stamps(d/f'{n}.stamps')) for n,v in vals.items()}
        graph=read(d/'startup_gate.json') if (d/'startup_gate.json').is_file() else {}
        elapsed=metric['exit_codes'].get('playback_elapsed_ns',0)/1e9
        metric.update(delivery=a,delivery_pass=all(x['exact_ordered_match'] for x in a.values()) and rel.qos_ok(graph,rr),consumer_scan_acceptance_pass=metric['scans']==len(vals['lidar']) and metric['scan_timing_pass'],playback_elapsed_s=elapsed,wall_pass=55<=elapsed<=90)
        arms[k]=metric;write(d/'sensor_delivery_audit.json',metric)
    good=all(x['runtime_pass'] and x['delivery_pass'] and x['consumer_scan_acceptance_pass'] and x['wall_pass'] for x in arms.values())
    pair=rel.paired_trajectory(out/'max_start/trajectory.tum',out/'max_end/trajectory.tum') if good else None
    write(out/'qualification.json',dict(experiment_id=r['experiment_id'],qualification_pass=good,arms=arms,pair=pair,scope='60s candidate LIO runtime only',header_origin_confirmed=False,accuracy_evaluated=False,gnss_observation_qualified=False,executable_catalog=False,promotion=False))
    need(good,'transition LIO prefix gate failed')
def main():
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['prepare','evaluate']);p.add_argument('--view',type=Path,required=True);p.add_argument('--normalization',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);x=p.parse_args();r=read(REQ);validate(r)
    if x.stage=='prepare':prepare(x.view,x.normalization,x.source,x.out,r)
    else:evaluate(x.view,x.normalization,x.out,r)
if __name__=='__main__':main()
