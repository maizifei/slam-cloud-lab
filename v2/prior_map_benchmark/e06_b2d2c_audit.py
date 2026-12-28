"""Unified evaluator-only audit of immutable E06 diagnostic native traces.
No algorithm rerun, retiming, global alignment, new seeds or reference leakage.
"""
import csv, hashlib, itertools, json, re, sys
from collections import Counter
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

def read(p):
    return json.loads(p.read_text())

def rows(p):
    with p.open() as f:
        return list(csv.DictReader(f))

def jsonrows(p):
    return [json.loads(s) for s in p.read_text().splitlines() if s.strip()]

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def unique_inventory(rr):
    d={int(x['stamp_ns']):int(x['bag_ns']) for x in rr}
    assert len(d)==len(rr), 'duplicate input cloud stamp'
    return d

def load_native(path):
    rows=[json.loads(line) for line in (path/'imu-odom.jsonl').read_text().splitlines()]
    first={}
    for x in rows:
        if x['pose'] is not None and x['frame']=='world' and x['stamp_ns']>0:
            first.setdefault(x['stamp_ns'],x)
    keys=np.array(sorted(first),dtype=np.int64)
    return keys,first,dict(outputs=len(rows),unique=len(first),nonincreasing=sum(a['stamp_ns']>=b['stamp_ns'] for a,b in zip(rows,rows[1:])))

def interp(t,series,ext):
    ts,rows,_=series
    i=int(np.searchsorted(ts,t))
    if i<len(ts) and ts[i]==t:
        a=rows[t];p=np.array(a['pose']);recv=a['recv_mono_ns'];gap=0
    elif i==0 or i==len(ts) or int(ts[i]-ts[i-1])>20_000_000:return None
    else:
        lo,hi=map(int,ts[i-1:i+1]);a,b=rows[lo],rows[hi];gap=hi-lo;w=(t-lo)/gap
        p0,p1=np.array(a['pose']),np.array(b['pose'])
        r=Slerp([0.,1.],Rotation.from_quat([p0[3:],p1[3:]]))([w]).as_quat()[0]
        p=np.r_[(1-w)*p0[:3]+w*p1[:3],r];recv=max(a['recv_mono_ns'],b['recv_mono_ns'])
    r=Rotation.from_quat(p[3:]);return (p[:3]+r.apply(ext[:3]),r*Rotation.from_matrix(ext[3:].reshape(3,3)),recv,gap)

def valid(p):
    return len(p)==7 and np.isfinite(p).all() and abs(np.linalg.norm(p[3:])-1)<=.01

def tum(p):
    for line in p.read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#'):continue
        f=line.split()
        assert len(f)==8, 'malformed native TUM'
        t=int(Decimal(f[0])*1_000_000_000);v=np.array(list(map(float,f[1:])))
        assert valid(v), 'invalid native pose'
        yield t,v

def qstats(x):
    return np.percentile(x,[50,95,99,100]).tolist() if len(x) else None

def error(p,g):
    delta=p[:3]-g[:3]
    return dict(xyz_m=float(np.linalg.norm(delta)),xy_m=float(np.linalg.norm(delta[:2])),z_m=float(abs(delta[2])),
                angle_deg=float(np.degrees((Rotation.from_quat(g[3:]).inv()*Rotation.from_quat(p[3:])).magnitude())))

def summarize(errors, epochs):
    a=[errors[t] for t in epochs if t in errors]; n=len(epochs)
    d=[x['xyz_m'] for x in a]; angle=[x['angle_deg'] for x in a]
    good=sum(x['class']=='correct' for x in a); danger=sum(x['class']=='danger' for x in a)
    cls=[errors[t]['class'] if t in errors else 'missing' for t in epochs]
    runs={}
    for k in ('missing','danger','not_correct'):
        best=0; best_s=0.; first=None; count=0
        for t,c in zip(epochs,cls):
            bad=(c!='correct') if k=='not_correct' else c==k
            if bad:
                if first is None:first=t;count=0
                count+=1;best=max(best,count);best_s=max(best_s,(t-first)/1e9)
            else:first=None
        runs[k]={'max_consecutive_epochs':best,'max_first_last_span_s':best_s}
    return dict(expected=n,matched=len(d),correct=good,danger=danger,missing=n-len(d),
                intermediate=len(d)-good-danger,coverage=len(d)/n if n else None,
                correct_rate_expected=good/n if n else None,danger_rate_expected=danger/n if n else None,
                rmse_m=float(np.sqrt(np.mean(np.square(d)))) if d else None,
                xy_rmse_m=float(np.sqrt(np.mean(np.square([x['xy_m'] for x in a])))) if d else None,
                z_rmse_m=float(np.sqrt(np.mean(np.square([x['z_m'] for x in a])))) if d else None,
                position_p50_p95_p99_max_m=qstats(d),angle_p50_p95_p99_max_deg=qstats(angle),runs=runs)

def main(root,out):
    ev=root/'evaluator';m=read(ev/'manifest.json');mh=sha(ev/'manifest.json')
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    assert len(ref)==m['reference_rows'] and all(valid(p) for p in ref.values())
    cloud=unique_inventory(rows(ev/'clouds.csv'))
    names=['S1-standalone-NDT','S1-standalone-GICP','S1-external-NDT','S1-external-GICP','S2','S3','S4','S5']
    rr={k:read(root/k/'receipt.json') for k in names}
    seed=rr['S4']['seed_stamp_ns'];assert seed in ref
    expected={t:b for t,b in cloud.items() if t>=seed}
    inclusive=sorted(set(ref)&set(expected))
    assert set(inclusive)=={t for t in ref if t>=seed}, 'reference population mismatch'
    epochs=[t for t in inclusive if t!=seed]
    receipts={};errors={};resource={};details={}
    for k,r in rr.items():
        assert r['complete'] and r['dataset']==m['dataset'] and r['seed_stamp_ns']==seed
        assert r.get('manifest_sha256',r.get('source_manifest_sha256'))==mh
        assert not r['formal_accuracy'] and not r['promotion']
        assert r.get('reference_access',r.get('reference_runtime_access')) is False
        assert r.get('map_unchanged',r.get('tiles_unchanged'))
        if 'seed_sha256' in r:assert r['seed_sha256']==m['seed_sha256']
        if 'map_sha256' in r:assert r['map_sha256']==m['map_sha256']
        if 'source_map_sha256' in r:assert r['source_map_sha256']==m['map_sha256']
        receipts[k]=sha(root/k/'receipt.json')
    def register(label,est,policy,res,extra):
        err={}
        for t in epochs:
            if t not in est:continue
            p,meta=est[t];assert valid(p)
            e=error(p,ref[t]);d=e['xyz_m'];a=e['angle_deg']
            e['class']='correct' if d<=.15 and a<=2 else ('danger' if d>.30 or a>5 else 'intermediate')
            e.update(meta);err[t]=e
        errors[label]=err;resource[label]=res;details[label]=dict(association=policy,**extra)
    for k in names[:4]:
        r=rr[k];p=root/k;sd=rows(p/'cloud-sends.csv');sent={int(x['stamp_ns']):x for x in sd}
        assert unique_inventory(sd)==cloud
        assert {t for t,x in sent.items() if x['seed_admitted']=='1'}==set(expected)
        assert r['seed_ack'] and r['sent_imu']==m['counts']['/livox/imu']
        assert r['external_odom']==('external' in k)
        if r['external_odom']:assert r['seed_anchor_tf'] and r['odom_available']==len(expected) and r['tf_emitted']==len(expected) and r['native_odom_seed_attempts']>0
        est={};dup=unexpected=0;lat=[]
        for x in jsonrows(p/'poses.jsonl'):
            if x['seed_ack_phase']:continue
            t=x['stamp_ns']
            if x['frame']!='map' or t not in expected:unexpected+=1;continue
            if t==seed:continue
            if t in est:dup+=1;continue
            dt=(x['recv_mono_ns']-int(sent[t]['sent_mono_ns']))/1e6
            age=(x['recv_mono_ns']-r['schedule_mono_ns']-(t-r['first_bag_ns']))/1e6
            lat.append(dt);est[t]=(np.array(x['pose']),dict(send_to_output_ms=dt,source_age_ms=age))
        register(k,est,'exact PC2 cloud stamp; seed and ack excluded',dict(track='ROS2 1x, separate runner',rss_kib=r['rss_hwm_kib'],native_cpu_s=r['cpu_ticks']/r['clock_ticks_per_sec'],playback_wall_s=r['playback_wall_s'],send_to_output_ms_p50_p95_p99_max=qstats(lat)),dict(duplicates=dup,unexpected=unexpected,native_odom_seed_attempts=r.get('native_odom_seed_attempts',0)))
    # S2/S3 receive CustomMsg, not PC2; audit both source inventories and use exact shared reference population.
    custom={k:unique_inventory(rows(root/k/'cloud-sends.csv')) for k in ('S2','S3')}
    assert custom['S2']==custom['S3'] and rr['S2']['stream_sha256']==rr['S3']['stream_sha256']
    assert rr['S2']['counts']==rr['S3']['counts']==rr['S2']['expected_counts']==rr['S3']['expected_counts']
    assert set(expected)<=set(custom['S2'])
    tf={}
    for x in jsonrows(root/'S2'/'tf.jsonl'):
        if x['pose'] is not None and x['frame']=='map' and x['child']=='base_link' and x['stamp_ns']>0:tf.setdefault(x['stamp_ns'],x)
    tf_series=(np.array(sorted(tf),dtype=np.int64),tf,None)
    assert len(tf)==rr['S2']['unique_stamps']
    for label,k,series,lever in [('S2-lidar-hypothesis','S2',tf_series,[0,0,0]),('S2-imu-hypothesis','S2',tf_series,[-.011,-.02329,.04412]),('S3-map','S3',load_native(root/'S3'),[-.011,-.02329,.04412])]:
        r=rr[k];est={};ext=np.r_[lever,np.eye(3).ravel()]
        for t in epochs:
            q=interp(t,series,ext)
            if q is None:continue
            xyz,rot,recv,gap=q
            age=(recv-r['schedule_mono_ns']-(t-r['first_bag_ns']))/1e6
            est[t]=(np.r_[xyz,rot.as_quat()],dict(bracket_gap_ns=gap,source_age_ms=age))
        register(label,est,'native pose exact or <=20ms bracket Slerp, no extrapolation; nominal lever',dict(track='ROS2 1x, separate runner',rss_kib=r['rss_hwm_kib'],native_cpu_s=r['cpu_s'],playback_wall_s=r['playback_wall_s']),dict(native_unique=len(series[0]),frame_hypothesis=(k=='S2')))
    for k in ('S4','S5'):
        r=rr[k];p=root/k;inv=rows(p/'cloud-inventory.csv')
        assert sha(p/'cloud-inventory.csv')==r['cloud_inventory_sha256'] and unique_inventory(inv)==expected
        est={};unmatched=duplicate=0
        if k=='S4':
            assert sha(p/'native-tum.txt')==r['native_tum_sha256'] and r['time_profile']=='header'
            ts=np.array(sorted(expected),dtype=np.int64)
            for t,v in tum(p/'native-tum.txt'):
                i=int(np.searchsorted(ts,t));q=int(ts[min((j for j in (i-1,i) if 0<=j<len(ts)),key=lambda j:abs(int(ts[j])-t))])
                if abs(q-t)>1_000_000:unmatched+=1;continue
                if q==seed:continue
                if q in est:duplicate+=1;continue
                est[q]=(v,dict(header_gap_ns=abs(q-t)))
            tm=(p/'native-time.txt').read_text()
            def get_time(s):return float(re.search(s,tm).group(1))
            elapsed=re.search(r'Elapsed .*?: ([0-9:.]+)',tm).group(1)
            wall=sum(float(v)*60**i for i,v in enumerate(reversed(elapsed.split(':'))))
            res=dict(track='offline GNU time native CLI',rss_kib=get_time(r'Maximum resident set size \(kbytes\): ([0-9]+)'),native_cpu_s=get_time(r'User time \(seconds\): ([\d.]+)')+get_time(r'System time \(seconds\): ([\d.]+)'),wall_s=wall)
            policy='native TUM nearest unique cloud <=1ms; header reference, nominal LiDAR center'
        else:
            lookup={int(x['normalized_ns']):int(x['stamp_ns']) for x in inv};assert len(lookup)==len(inv)
            p2=p/'native';assert sha(p2/'frames.csv')==r['frames.csv_sha256'] and sha(p2/'traj_localization.txt')==r['traj_localization.txt_sha256']
            fs=rows(p2/'frames.csv');state={int(x['stamp_ns']):x for x in fs};assert len(state)==len(fs) and set(state)==set(lookup)
            for t,v in tum(p2/'traj_localization.txt'):
                if t not in lookup or abs(lookup[t]-t)>1_000_000:unmatched+=1;continue
                q=lookup[t]
                if q==seed:continue
                if q in est:duplicate+=1;continue
                ext=np.array(r['nominal_T_lidar_imu']);rot=Rotation.from_quat(v[3:])*Rotation.from_quat(ext[3:]).inv()
                est[q]=(np.r_[v[:3]-rot.apply(ext[:3]),rot.as_quat()],dict(header_gap_ns=abs(q-t),native_state=state[t]['state']))
            res=dict(track='offline native CPU replay',rss_kib=r['peak_rss_kib'],native_cpu_s=r['user_cpu_s']+r['system_cpu_s'],wall_s=r['wall_s'],stage_ms={k:qstats([float(x[k]) for x in fs]) for k in ('t_load_ms','t_preprocess_ms','t_odometry_ms')})
            policy='exact native converter frame and <=1ms original header equivalence; nominal inverse extrinsic'
        register(k+'-map',est,policy,res,dict(unmatched_native=unmatched,duplicate_native=duplicate))
    evidence_paths={'evaluator':['manifest.json','clouds.csv','reference.csv'],
                    **{k:['receipt.json','cloud-sends.csv','poses.jsonl'] for k in names[:4]},
                    'S2':['receipt.json','cloud-sends.csv','tf.jsonl'],
                    'S3':['receipt.json','cloud-sends.csv','imu-odom.jsonl'],
                    'S4':['receipt.json','cloud-inventory.csv','native-tum.txt','native-time.txt'],
                    'S5':['receipt.json','cloud-inventory.csv','native/frames.csv','native/traj_localization.txt']}
    trace_sha256={f'{k}/{f}':sha(root/k/f) for k,paths in evidence_paths.items() for f in paths}
    all_metrics={k:summarize(v,epochs) for k,v in errors.items()}
    for k,v in errors.items():
        ages=[a['source_age_ms'] for a in v.values() if 'source_age_ms' in a]
        if ages:
            all_metrics[k]['source_age_ms_p50_p95_p99_max']=qstats(ages)
            all_metrics[k]['timely_correct']=sum(a['class']=='correct' and a.get('source_age_ms',float('inf'))<=250 for a in v.values())
        if k=='S5-map':
            all_metrics[k]['native_tracking_matched']=sum(a.get('native_state')=='TRACKING' for a in v.values())
            all_metrics[k]['native_tracking_danger']=sum(a.get('native_state')=='TRACKING' and a['class']=='danger' for a in v.values())
    pairs={}
    for a,b in itertools.combinations(errors,2):
        common=sorted(set(errors[a])&set(errors[b]))
        pairs[a+'__'+b]={'common':len(common),'a':summarize(errors[a],common),'b':summarize(errors[b],common)}
    out.mkdir(parents=True,exist_ok=True)
    result=dict(stage='E06-B2-D2-C',dataset=m['dataset'],manifest_sha256=mh,receipt_sha256=receipts,trace_sha256=trace_sha256,source_map_sha256=m['map_sha256'],seed_stamp_ns=seed,seed_excluded_for_all=True,legacy_inclusive_denominator=len(inclusive),common_expected_denominator=len(epochs),pc2_post_seed_clouds=len(expected),custom_post_seed_clouds=len(custom['S2']),custom_stamp_overlap=len(set(expected)&set(custom['S2'])),custom_bag_stamp_identical=sum(custom['S2'][t]==b for t,b in expected.items()),metrics=all_metrics,association_details=details,resources=resource,pairwise=pairs,all_method_common=len(set.intersection(*(set(v) for v in errors.values()))),formal_accuracy=False,promotion=False,rank_allowed=False,qualification='diagnostic shared reference epochs, separate native association and startup policies; separate runtime tracks/runner resources; S2 frame hypotheses not ranked, no formal calibration or full sequence')
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    columns=['method','stamp_ns','class','xyz_m','xy_m','z_m','angle_deg','send_to_output_ms','source_age_ms','bracket_gap_ns','header_gap_ns','native_state']
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=columns);w.writeheader()
        for k,v in errors.items():
            for t in epochs:w.writerow(dict(method=k,stamp_ns=t,**v.get(t,dict(**{'class':'missing'}))))
    print(m['dataset'],len(epochs),{k:[v['matched'],v['correct'],v['danger'],v['rmse_m']] for k,v in all_metrics.items()})

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
