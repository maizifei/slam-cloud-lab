"""A2-A contract: standalone local LIO + offline prior map observation, no HF."""
import argparse,csv,math,os,re
from pathlib import Path
import yaml
import a1,full_r4 as base,full_r5 as r5,startup_diag as d
from native import require,read,write,digest,check_input
HERE=Path(__file__).resolve().parent
OUT=Path('evidence/v2-map-split-a2a')
REQ=HERE/'a2-split-retry.json'
ORIGINAL=HERE/'a2-split-request.json'
def resolve(r):
    expected=dict(experiment_id='V2-P1-07-A2-A',base_request='a1-full-r5-request.json',prior_run=50761433000,prior_artifact=17421482898,prior_artifact_sha256='6a0f73809a15790d604364a7bbcfe8db320289bd114aeb6567961ad4b67794bf',duration_s=60,rate=1.,sample_stride=10,promotion=False,gnss_replayed=False,hf_launched=False)
    require(read(ORIGINAL)==expected,'original A2-A request changed')
    expected.update(experiment_id='V2-P1-07-A2-A-R',retry_of='V2-P1-07-A2-A',failed_run=50768548731,failed_compact=17422978925,failed_compact_sha256='0e0108f74cb2130fd6d4391b4bea9806e092ca3b81b86c1c6941f2163bc69776')
    require(r==expected,'A2-A-R request changed')
    p=r5.resolve(read(r5.REQ));p.update(r);return p
def prepare(p):
    base.prepare(p)
    cfg=yaml.safe_load((a1.MAP_INPUT/'localization.yaml').read_text());q=cfg['/**']['ros__parameters']
    seed=q['lio.relocation.init_pose'];require(len(seed)==6 and all(math.isfinite(v) for v in seed),'bad same-start prior')
    q.update({'lio.map.save_map':False,'lio.relocation.update_map':False,'lio.output.map':False,'lio.output.dense':False,'lio.output.robot':False})
    (OUT/'mapping.yaml').write_text(yaml.safe_dump(cfg));(OUT/'seed.txt').write_text(' '.join(map(str,seed))+'\n')
    for f in ('mapping.yaml','seed.txt'):(OUT/f).chmod(0o444)
    write(OUT/'source.json',dict(mapping_config_sha256=digest(OUT/'mapping.yaml'),seed_sha256=digest(OUT/'seed.txt'),seed_scope='historical same-start configured prior, no query truth',local_mapping_mode=True,packet='downsampled deskewed IMU frame with same LIO state pose, state stamp vs actual scan end recorded separately',map_only_for_offline_matcher=True))
def parse_track(path,packets=False):
    rows={}
    for line in path.read_text().splitlines():
        x=line.split();x=x[1:] if packets else x
        n=int(x[0]);v=list(map(float,x[1:]));require(len(v)==7 and all(math.isfinite(t) for t in v) and abs(math.sqrt(sum(t*t for t in v[3:]))-1)<.002 and n not in rows,'invalid pose packet')
        require(not rows or n>next(reversed(rows)),'nonmonotone stamps');rows[n]=v
    return rows
def check_match(path,stamps,drop):
    with path.open() as f:rows=list(csv.DictReader(f))
    require([int(r['stamp_ns']) for r in rows]==stamps,'matcher did not process exact packet sequence')
    prev=None;accepted=0;forced=0;reasons={};metrics={k:[] for k in ('overlap','rmse_m','shift_m','angle_deg','fit_ms')}
    for i,r in enumerate(rows):
        good=r['accepted']=='1';reason=r['reason'];reasons[reason]=reasons.get(reason,0)+1
        t=tuple(float(r['map_odom_'+k]) for k in ('x','y','z','qx','qy','qz','qw'))
        require(all(math.isfinite(x) for x in t),'nonfinite map transform')
        if not good and prev is not None:require(t==prev,'rejected observation changed map-odom pose')
        if drop and 15<=i<25:
            require(not good and reason=='forced_missing','fault injection failed');forced+=1
        if good:
            require(reason=='accepted' and float(r['overlap'])>=.45 and 0<=float(r['rmse_m'])<=.30 and float(r['shift_m'])<=2 and float(r['angle_deg'])<=15,'acceptance gate invariant')
            accepted+=1
            for k in metrics:
                v=float(r[k]) if k in r else 0.;require(math.isfinite(v),'nonfinite accepted metric');metrics[k].append(v)
        prev=t
    require(not drop or forced==10,'forced gap incomplete')
    summary={k:dict(min=min(v),median=sorted(v)[len(v)//2],p95=sorted(v)[int(.95*(len(v)-1))],max=max(v)) for k,v in metrics.items() if v}
    return dict(accepted_metrics=summary,packets=len(rows),accepted=accepted,reasons=reasons,forced_gap_frames=forced,post_gap_accepted=sum(r['accepted']=='1' for r in rows[25:]),acceptance_fraction=accepted/len(rows),rejected_transform_unchanged=True)
def evaluate(p):
    inp=check_input(Path('runner-input'));r=read(OUT/'data-evidence/bag_audit.json')
    require(base.verify(p,r['current'],inp['files'])==r and digest(a1.MAP_PATH)==p['map_sha256'],'raw map/sensor lock')
    source=read(OUT/'source.json')
    require(digest(OUT/'mapping.yaml')==source['mapping_config_sha256'] and digest(OUT/'seed.txt')==source['seed_sha256'],'config changed')
    root=Path('split-private');expect={}
    for k in ('imu','lidar'):
        v,bad=d.parse(OUT/f'expected_{k}.stamps');prior,err=d.parse(r5.D1/f'expected_{k}.stamps')
        require(not bad and not err and prior[:len(v)]==v,'D1 input prefix changed')
        expect[k]=d.receipt(v,*d.parse(root/f'{k}.stamps'))
    graph=read(root/'qualification.json');quality=graph.get('qualification_pass') and all(any(x['name']=='super_lio' and x['reliability']=='1' for x in graph['sensor_subscriptions'][t]) for t in d.TOPICS)
    local=parse_track(root/'local.txt');packets=parse_track(root/'packets.txt',True);ts=list(packets)
    require(len(local)>=500 and len(ts)>=50,'insufficient local LIO/packet coverage')
    require(all(n in local and max(abs(x-y) for x,y in zip(v,local[n]))<=1e-7 for n,v in packets.items()),'packet pose not same-stamp LIO pose')
    rows=list(local.values());steps=[math.dist(a[:3],b[:3]) for a,b in zip(rows,rows[1:])]
    log=(root/'lio.log').read_text(errors='replace')
    timing=[(float(a),float(b),int(n)) for a,b,n in re.findall(r'MAP_SPLIT_PACKET state_stamp=([\d.]+) scan_end=([\d.]+) points=(\d+)',log)]
    require(len(timing) in (len(ts),len(ts)+1),'packet publication count mismatch')
    # A lazy publisher may miss only its first packet during discovery; explicitly report this.
    missing_initial_packet=len(timing)-len(ts);timing=timing[missing_initial_packet:]
    require(all(abs(t[0]-n/1e9)<2e-6 for n,t in zip(ts,timing)),'packet/wire time mismatch')
    max_offset=max(abs(a-b) for a,b,_ in timing);max_gap=max(b-a for a,b in zip(local,list(local)[1:]))/1e9
    source_hash=read(OUT/'packet-source.json')
    require(digest(root/'local.txt')==source_hash['local_pose_sha256'] and digest(root/'packets.txt')==source_hash['packet_manifest_sha256'],'matcher mutated input')
    for name,h in source_hash['cloud_sha256'].items():require(digest(root/name)==h,'matcher changed cloud')
    arms={k:check_match(root/'results'/(k+'.csv'),ts,k=='drop') for k in ('nominal','drop')}
    transport=all(v['exact_ordered_match'] for v in expect.values()) and bool(quality)
    local_ok=max(steps)<=2 and max_gap<=1 and max_offset<=.02
    executed=transport and local_ok and arms['nominal']['packets']==len(ts)
    candidate=executed and arms['nominal']['acceptance_fraction']>=.5 and arms['drop']['post_gap_accepted']>0
    write(OUT/'sensor_delivery_audit.json',dict(transport_pass=transport,topics=expect))
    write(OUT/'evaluation.json',dict(experiment_id=p['experiment_id'],local=dict(samples=len(local),max_step_m=max(steps),max_gap_s=max_gap,cloud_packets=len(ts),missing_initial_packet=missing_initial_packet,max_state_stamp_to_scan_end_s=max_offset,pose_identity_pass=True),arms=arms,packet_source_receipt=source_hash,diagnostic_complete=executed,candidate_health_screen_pass=candidate,independent_accuracy=False,promotion=False,profile_b_qualified=False))
    write(OUT/'gate.json',dict(diagnostic_complete=executed,candidate_health_screen_pass=candidate,profile_b_qualified=False,map_hf_precision_pass=False,promotion=False))
    require(executed,'local/transport gate failed')
def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['plan','recover','prepare','expected','evaluate','hash-packets']);x=ap.parse_args();p=resolve(read(REQ));base.OUT=a1.OUT=r5.OUT=d.OUT=OUT
    if x.action=='plan':
        write(OUT/'resolved-plan.json',p)
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('key='+p['contract_key']+'\nsnapshot='+p['decoder_snapshot']+'\n')
    elif x.action=='recover':r5.recover(p)
    elif x.action=='prepare':prepare(p)
    elif x.action=='expected':d.expected(p)
    elif x.action=='hash-packets':
        root=Path('split-private');write(OUT/'packet-source.json',dict(local_pose_sha256=digest(root/'local.txt'),packet_manifest_sha256=digest(root/'packets.txt'),cloud_sha256={f.name:digest(f) for f in sorted(root.glob('scan-*.pcd'))}))
    else:evaluate(p)
if __name__=='__main__':main()
