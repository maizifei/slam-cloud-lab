"""C3-B-B-R: invariant sensor input, reliable transport and exact receipts.
The three policies are unchanged. Receipt pass is not header/accuracy proof.
"""
import argparse,hashlib,sqlite3,struct
from pathlib import Path
from collections import Counter
import numpy as np
import yaml
import replay_candidate as orig
from consumer_audit import read,write,digest,need,stamp
from patch_ouster import POLICIES
REQ=Path(__file__).resolve().parent/'c3bb-retry-request.json'
def seq_digest(values):
    h=hashlib.sha256()
    for value in values:
        h.update(struct.pack('<q',value))
    return h.hexdigest()
def expected_stamps(view,r):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2,Imu
    files=list((view/'sensors').glob('*.db3'));need(len(files)==1,'expected a single candidate db')
    names={r['lidar_topic']:('lidar',PointCloud2),r['imu_topic']:('imu',Imu)}
    values={'lidar':[],'imu':[]}
    with sqlite3.connect(files[0].resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        for name,blob in con.execute('select topics.name,messages.data from messages join topics on messages.topic_id=topics.id where topics.name in (?,?) order by messages.id',(r['lidar_topic'],r['imu_topic'])):
            key,cls=names[name];values[key].append(stamp(deserialize_message(blob,cls)))
    for k,v in values.items():
        need(len(v)==r['delivery_counts'][k] and len(set(v))==len(v) and all(a<b for a,b in zip(v,v[1:])),'input callback identity not unique and monotonic')
    return values
def read_stamps(path):
    if not path.is_file():return [],1
    out=[];errors=0
    for line in path.read_text().splitlines():
        try:
            a,b=map(int,line.split())
            if not 0<=b<10**9:raise ValueError
            out.append(a*10**9+b)
        except (ValueError,OverflowError):errors+=1
    return out,errors
def receipt(expected,observed,malformed):
    ec=Counter(expected);oc=Counter(observed)
    missing=sum((ec-oc).values());extra=sum((oc-ec).values())
    exact=expected==observed and malformed==0
    return dict(exact_ordered_match=exact,expected_count=len(expected),observed_count=len(observed),missing=missing,extra=extra,duplicate_count=len(observed)-len(set(observed)),malformed=malformed,expected_sha256=seq_digest(expected),observed_sha256=seq_digest(observed))
def qos_ok(graph,r):
    return graph.get('qualification_pass') is True and all(any(x['name']=='super_lio' and x['reliability']=='1' and x['durability']=='2' for x in graph.get('sensor_subscriptions',{}).get(t,[])) for t in (r['lidar_topic'],r['imu_topic']))
def prepare(view,norm,src,out,r):
    orig.prepare(view,norm,src,out,r)
    # Exact input receipts never traverse JSON numbers interpreted by JS.
    values=expected_stamps(view,r)
    # Expected receipts are generated locally from the verified read-only bag.
    for k,v in values.items():(out/f'expected_{k}.stamps').write_text(''.join(f'{t//10**9} {t%10**9}\n' for t in v))
    plan=read(out/'resolved-plan.json')
    plan['expected_delivery']={k:dict(count=len(v),ordered_ns_sha256=seq_digest(v)) for k,v in values.items()}
    plan['common_overrides']['lio.sensor.replay_reliable']=True
    plan['transport_override']='reliable volatile keep_last, 20 lidar / 500 imu; exact callback receipts'
    plan['scope']='three LIO-only diagnostic arms; identical sensor view; no GNSS/HF/reference/accuracy'
    pub={}
    for topic,depth in ((r['lidar_topic'],20),(r['imu_topic'],500)):
        pub[topic]=dict(history='keep_last',depth=depth,reliability='reliable',durability='volatile')
    (out/'sensor_qos.yaml').write_text(yaml.safe_dump(pub,sort_keys=False))
    plan['publisher_qos_sha256']=digest(out/'sensor_qos.yaml')
    for policy in POLICIES:
        d=out/policy;p=d/'super_lio.yaml';cfg=yaml.safe_load(p.read_text())
        cfg['/**']['ros__parameters']['lio.sensor.replay_reliable']=True
        p.write_text(yaml.safe_dump(cfg,sort_keys=False))
    plan['config_sha256']={p:digest(out/p/'super_lio.yaml') for p in POLICIES}
    write(out/'resolved-plan.json',plan)
def paired_trajectory(a,b):
    # Same numeric timestamps only as a diagnostic; poses use their own time convention
    # and initialization frame. Not a truth comparison or time-origin selector.
    try:
        x=np.loadtxt(a,ndmin=2);y=np.loadtxt(b,ndmin=2)
        if x.shape[1]!=8 or y.shape[1]!=8 or len(x)<2 or len(y)<2 or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)) or not np.all(np.diff(x[:,0])>0) or not np.all(np.diff(y[:,0])>0):return None
        lo=max(x[0,0],y[0,0]);hi=min(x[-1,0],y[-1,0])
        if hi-lo<1:return None
        t=lo+np.arange(int((hi-lo)*10)+1)/10
        X=np.column_stack([np.interp(t,x[:,0],x[:,i]) for i in (1,2,3)])
        Y=np.column_stack([np.interp(t,y[:,0],y[:,i]) for i in (1,2,3)])
        e=np.linalg.norm((X-X[0])-(Y-Y[0]),axis=1)
        return dict(samples=len(t),span_s=float(t[-1]-t[0]),rmse_m=float(np.sqrt(np.mean(e**2))),p95_m=float(np.quantile(e,.95)),max_m=float(e.max()),scope='same numeric timestamp interpolation, translation-aligned only; not accuracy')
    except (OSError,ValueError):return None
def evaluate(view,norm,out,r):
    m=orig.validate(view,norm,r);plan=read(out/'resolved-plan.json')
    need(m==plan['input_manifest'],'candidate input changed')
    need(digest(out/'sensor_qos.yaml')==plan['publisher_qos_sha256'],'publisher QoS changed')
    values={}
    for key in ('lidar','imu'):
        v,e=read_stamps(out/f'expected_{key}.stamps')
        need(e==0 and len(v)==r['delivery_counts'][key] and seq_digest(v)==plan['expected_delivery'][key]['ordered_ns_sha256'],'expected stamps receipt changed')
        values[key]=v
    arms={}
    for p in POLICIES:
        d=out/p;need(digest(d/'super_lio.yaml')==plan['config_sha256'][p],'config changed')
        result=orig.metrics(d,p,r)
        audit={k:receipt(v,*read_stamps(d/f'{k}.stamps')) for k,v in values.items()}
        graph=read(d/'startup_gate.json') if (d/'startup_gate.json').exists() else {}
        delivery=all(a['exact_ordered_match'] for a in audit.values()) and qos_ok(graph,r)
        elapsed=result.get('exit_codes',{}).get('playback_elapsed_ns',0)/1e9
        wall_ok=r['min_playback_elapsed_s']<=elapsed<=r['max_playback_elapsed_s']
        result.update(delivery_pass=delivery,subscriber_qos_pass=qos_ok(graph,r),delivery=audit,playback_elapsed_s=elapsed,playback_elapsed_gate_pass=wall_ok,consumer_scan_acceptance_pass=result['scans']==r['delivery_counts']['lidar'] and result['scan_timing_pass'])
        write(d/'sensor_delivery_audit.json',dict(policy=p,delivery_pass=delivery,subscriber_qos_pass=qos_ok(graph,r),topics=audit))
        arms[p]=result
    transport=all(a['delivery_pass'] for a in arms.values())
    corrected=all(arms[p]['runtime_pass'] for p in ('max_start','max_end'))
    # No causal trajectory comparison if delivery sequences differ.
    pairs={}
    accepted=all(a['consumer_scan_acceptance_pass'] for a in arms.values())
    if transport and accepted and all(a['playback_elapsed_gate_pass'] for a in arms.values()):
        for a,b in (('legacy_last_start','max_start'),('legacy_last_start','max_end'),('max_start','max_end')):
            pairs[a+'__'+b]=paired_trajectory(out/a/'trajectory.tum',out/b/'trajectory.tum')
    wall=all(a['playback_elapsed_gate_pass'] for a in arms.values())
    q=transport and accepted and corrected and wall
    write(out/'qualification.json',dict(experiment_id=r['experiment_id'],qualification_pass=q,transport_exact_pass=transport,consumer_scan_acceptance_pass=accepted,playback_elapsed_gate_pass=wall,corrected_runtime_gate_pass=corrected,arms=arms,paired_diagnostics=pairs,legacy_diagnostic_only=True,header_origin_confirmed=False,promotion=False,accuracy_evaluated=False,algorithm_run=any(a['scans']>0 for a in arms.values())))
    if not q:raise SystemExit('exact delivery or corrected runtime gate failed; see receipts')
def main():
    p=argparse.ArgumentParser();p.add_argument('stage',choices=['prepare','evaluate']);p.add_argument('--view',type=Path,required=True);p.add_argument('--normalization',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    r=read(REQ)
    need(r['experiment_id']=='V2-P1-06-C3-B-B-R' and r['policies']==list(POLICIES) and r['rate']==1.0 and r['delivery_counts']=={'lidar':800,'imu':7999} and r['exact_delivery_required'] and not r['promotion'] and not r['header_origin_confirmed'],'request invalid')
    if a.stage=='prepare':prepare(a.view,a.normalization,a.source,a.out,r)
    else:evaluate(a.view,a.normalization,a.out,r)
if __name__=='__main__':main()
