"""Full-sequence runtime qualification, using the immutable C4-B-R data contract."""
import argparse,hashlib,json,math,os,sys,tempfile,zipfile
from pathlib import Path
import numpy as np
import transition_replay as short
import transition_normalize as normal
import replay_reliable as rel
import reference_audit as ref
from consumer_audit import read,write,need,digest
HERE=Path(__file__).resolve().parent
REQ=HERE/'c4c-request.json'
PRIVATE=Path('transition-prior')
NORM=Path('evidence/fpv2-c4b/normalization')
OUT=Path('evidence/fpv2-c4b/replay')
VIEW=Path('transition-work/view')
SOURCE=Path('consumer-source')
def validate(r):
    need(r==dict(experiment_id='V2-P1-06-C4-C',prior_run=50771119701,
        compact=dict(id=17427316052,digest='sha256:5b586cb25b7de6bf8a0d670202e81ef58c22a95fb2e7da045ca871c3b50ef6cf'),
        raw=dict(id=17425669821,digest='sha256:7ca1c177d6098ddd3e07805a4ade84831ebba08b68aa719e01fe60228d5a5733'),
        contract_key='d461bb0908f9ecd4c78941395f1402f66b52834cd23304d5c0df041842b37e92',
        delivery_counts=dict(imu=37490,lidar=3749),policies=['max_start','max_end'],rate=1.,promotion=False,executable_catalog=False),'C4-C request lock')
def previous(r,c,z):
    def get(p):return json.loads(ref.member(c,p))
    q=get('replay/qualification.json');p=get('replay/resolved-plan.json');n=get('normalization/qualification.json');v=get('normalization/conversion.json')
    need(q['experiment_id']=='V2-P1-06-C4-B-R' and q['qualification_pass'] and n['normalization_pass'] and n['contract_key']==r['contract_key'] and v['semantic_readback_equal'] and not q['promotion'],'prior qualification')
    PRIVATE.mkdir(mode=0o700);PRIVATE.chmod(0o700)
    for k,ct in [('imu',6000),('lidar',600)]:
        b=ref.member(z,'replay/expected_'+k+'.stamps');a=ref.stamps(b)
        need(len(a)==ct and rel.seq_digest(a)==p['expected_delivery'][k]['sha256'],'prior exact callback lock')
        for arm in r['policies']:
            need(ref.member(z,'replay/'+arm+'/'+k+'.stamps')==b and q['arms'][arm]['delivery_pass'],'prior arm exact callback')
        (PRIVATE/(k+'.stamps')).write_bytes(b)
    for arm in r['policies']:
        b=ref.member(z,'replay/'+arm+'/trajectory.tum')
        need(len(ref.parse_tum(b)[0])==q['arms'][arm]['poses'],'prior pose lock')
        (PRIVATE/(arm+'.tum')).write_bytes(b)
    # Only input/provenance receipts visible to the estimator, not old poses.
    OUT.mkdir(parents=True,exist_ok=True)
    write(PRIVATE/'prior-input-lock.json',dict(prior_run=r['prior_run'],compact=r['compact'],raw=r['raw'],input_manifest=p['input_manifest'],config_sha256=p['configs'],semantic_hash=v['source_ordered_sha256'],prefix=p['expected_delivery'],source_receipt=get('normalization/source-receipt.json'),reference_sha256=get('normalization/bundle-manifest.json')['files']['reference/position_candidate.tum']))
    (OUT/'prior-input-lock.json').write_bytes((PRIVATE/'prior-input-lock.json').read_bytes())
def preflight(r):
    with tempfile.TemporaryDirectory() as td:
        p=Path(td)
        with zipfile.ZipFile(normal.c.fetch_zip(r['compact'],p)) as c,zipfile.ZipFile(normal.c.fetch_zip(r['raw'],p)) as z:previous(r,c,z)
def check(r):
    base=read(normal.REQ);normal.validate(base);m=short.check(VIEW,NORM,base)
    lock=read(OUT/'prior-input-lock.json');cv=read(NORM/'conversion.json')
    need(m['contract_key']==r['contract_key'] and cv['source_ordered_sha256']==cv['readback_ordered_sha256']==lock['semantic_hash'],'full rebuild semantic identity')
    old=lock['input_manifest']
    need(all(m[k]==old[k] for k in ('dataset','sequence','contract_key','observation','roles','topic_inventory')) and m['files']['calibration.json']==old['files']['calibration.json'],'candidate input identity')
    need(read(NORM/'source-receipt.json')['files']==lock['source_receipt']['files'],'source identity')
    return base,m,lock
def prepare(r):
    base,m,lock=check(r)
    # Reuse unchanged short replay config generation, then expand only playback extent.
    short.prepare(VIEW,NORM,SOURCE,OUT,base)
    plan=read(OUT/'resolved-plan.json')
    need(plan['configs']==lock['config_sha256'] and plan['expected_delivery']==lock['prefix'],'short prefix/config changed')
    rr=dict(lidar_topic=base['roles']['lidar'],imu_topic=base['roles']['imu'],delivery_counts=r['delivery_counts'])
    vals=rel.expected_stamps(VIEW,rr)
    for k,a in vals.items():
        n=lock['prefix'][k]['count'];need(rel.seq_digest(a[:n])==lock['prefix'][k]['sha256'],'prior prefix identity')
        (OUT/f'expected_{k}.stamps').write_text(''.join(f'{t//10**9} {t%10**9}\n' for t in a))
    plan.update(request=r,expected_delivery={k:dict(count=len(v),sha256=rel.seq_digest(v)) for k,v in vals.items()},scope='full 1x candidate LIO-only, no reference/accuracy/clock qualification')
    write(OUT/'resolved-plan.json',plan)
def metrics(d,policy,vals,rr):
    # Full scan validation uses the original timing invariant without the short run 800-frame cap.
    codes=read(d/'runtime.json');graph=read(d/'startup_gate.json')
    scans=short.orig.SCAN.findall((d/'lio.log').read_text(errors='replace'))
    errors=0;hdr=[]
    for name,h,s,e,l,m,n in scans:
        h,s,e,l,m=map(float,(h,s,e,l,m));hdr.append(h)
        errors+=int(name!=policy or int(n)<=0 or l>m+1e-8 or abs(s-(h-m if policy=='max_end' else h))>2e-6 or abs(e-(h if policy=='max_end' else h+m))>2e-6)
    timing=len(hdr)==len(vals['lidar']) and errors==0 and all(abs(h-t/1e9)<2e-6 for h,t in zip(hdr,vals['lidar'])) and all(a<b for a,b in zip(hdr,hdr[1:]))
    delivered={k:rel.receipt(v,*rel.read_stamps(d/f'{k}.stamps')) for k,v in vals.items()}
    delivery=all(x['exact_ordered_match'] for x in delivered.values()) and rel.qos_ok(graph,rr)
    t,p=ref.parse_tum((d/'trajectory.tum').read_bytes());dt=np.diff(t)/1e9;step=np.linalg.norm(np.diff(p,axis=0),axis=1)
    span=(t[-1]-t[0])/1e9;elapsed=codes.get('playback_elapsed_ns',0)/1e9
    good=bool(delivery and timing and codes['replay_exit']==0 and codes['pre_replay_live'] and codes['post_replay_live'] and len(t)>=math.ceil(.95*len(vals['lidar'])) and span>=365 and np.max(dt)<=1 and np.max(step)<=2 and np.max(np.linalg.norm(p,axis=1))<1000 and 370<=elapsed<=460)
    return dict(runtime_pass=good,delivery_pass=delivery,scan_timing_pass=timing,delivery=delivered,scans=len(hdr),timing_error_frames=errors,poses=len(t),span_s=float(span),max_gap_s=float(np.max(dt)),max_step_m=float(np.max(step)),path_length_m=float(np.sum(step)),end_position_m=p[-1].tolist(),playback_elapsed_s=elapsed,exit_codes=codes)
def evaluate(r):
    b,m,lock=check(r);p=read(OUT/'resolved-plan.json');need(p['input_manifest']==m and digest(OUT/'sensor_qos.yaml')==p['qos_sha256'],'view or QoS changed')
    vals={}
    for k,v in p['expected_delivery'].items():
        a,err=rel.read_stamps(OUT/f'expected_{k}.stamps');need(not err and len(a)==v['count'] and rel.seq_digest(a)==v['sha256'],'expected callback lock');vals[k]=a
    rr=dict(lidar_topic=b['roles']['lidar'],imu_topic=b['roles']['imu'])
    arms={}
    for k in r['policies']:
        d=OUT/k;need(digest(d/'super_lio.yaml')==lock['config_sha256'][k],'config changed')
        try:arms[k]=metrics(d,k,vals,rr)
        except (OSError,ValueError,KeyError) as e:arms[k]=dict(runtime_pass=False,failure_type=type(e).__name__)
        write(d/'sensor_delivery_audit.json',arms[k])
    good=all(v['runtime_pass'] for v in arms.values())
    pair=rel.paired_trajectory(OUT/'max_start/trajectory.tum',OUT/'max_end/trajectory.tum') if good else None
    write(OUT/'qualification.json',dict(experiment_id=r['experiment_id'],qualification_pass=good,arms=arms,pair=pair,scope='full LIO runtime; no independent accuracy',header_origin_confirmed=False,gnss_observation_qualified=False,executable_catalog=False,promotion=False))
    need(good,'full candidate runtime not qualified')
def reference(r):
    # Only evaluator/root may access private source position reference and prior runs.
    q=read(OUT/'qualification.json');need(q['qualification_pass'],'runtime gate')
    lock=read(PRIVATE/'prior-input-lock.json');need(lock==read(OUT/'prior-input-lock.json'),'prior lock changed');p=Path('transition-work/store')/r['contract_key']/'reference/position_candidate.tum'
    need(digest(p)==lock['reference_sha256'],'private reference SHA lock')
    t,x=ref.parse_tum(p.read_bytes());tracks={k:ref.parse_tum((OUT/k/'trajectory.tum').read_bytes()) for k in r['policies']}
    raw_q={tuple(l.split()[4:]) for l in p.read_text().splitlines() if l.strip() and not l.lstrip().startswith('#')}
    result=dict(experiment_id=r['experiment_id'],rows=len(t),distinct_quaternion_rows=len(raw_q),reference_path_length_numeric=float(np.linalg.norm(np.diff(x,axis=0),axis=1).sum()),reference_units_confirmed=False,reference_frame_confirmed=False,clock_confirmed=False,independence_confirmed=False,reference_pose_qualified=False,independent_accuracy_evaluated=False)
    # Conditional no-scale fit: first 20s, held out thereafter, same numerical stamps; no time offset fitting.
    try:
        params=dict(comparison_grid_ns=100000000,prefix_alignment_ns=20000000000,max_interpolation_gap_ns=300000000,displacement_interval_ns=5000000000,min_secondary_singular_ratio=.01)
        v=ref.compare((t,x),tracks,params)
        v['scope']='unregistered position-only reference, assuming reference axes in metres; same numeric timestamp, no time shift, rigid prefix fit and held-out diagnostic only; NOT independent ATE/RPE'
        result['conditional_comparison']=v
    except ValueError:result['conditional_comparison']=dict(available=False,reason='reference coverage or fit rank insufficient')
    prior={}
    for k in r['policies']:prior[k]=rel.paired_trajectory(PRIVATE/(k+'.tum'),OUT/k/'trajectory.tum')
    result['prior_60s_comparison']=prior
    write(OUT/'reference-audit.json',result)
def main():
    a=argparse.ArgumentParser();a.add_argument('stage',choices=['preflight','prepare','evaluate','reference']);x=a.parse_args()
    r=read(REQ);validate(r);globals()[x.stage](r)
if __name__=='__main__':main()
