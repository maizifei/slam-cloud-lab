"""Recover the *same* completed Map-3-A1 run; never replay or change native output."""
import base64,collections as C,hashlib,json,shutil,struct,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt
sys.path.insert(0,str(U/'map1c3b3'))
import full as f
p=f.p;IMU,LIO,GNSS,MAP,ANCHOR=f.IMU,f.LIO,f.GNSS,f.MAP,f.ANCHOR
SCAN='/map2/deskewed_imu_cloud'
P=p.read(U/'map1c3b3/LOCAL_PLAN.json')
POLICIES=('K12','MS12-6','K12-MS-guard')
def sha(b):return hashlib.sha256(b).hexdigest()
def decode_cdr(b):
    # Exact observed little-endian CDR1 nav_msgs/Odometry layout, alignment
    # is relative to the four-byte encapsulation. No ROS replay or reserialization.
    assert b[:4]==b'\x00\x01\x00\x00'
    sec,ns=struct.unpack_from('<iI',b,4);assert 0<=ns<10**9
    i=12;frames=[]
    for _ in range(2):
        i=4+(i-4+3)//4*4;n=struct.unpack_from('<I',b,i)[0]
        assert 1<=n<=100 and b[i+3+n]==0
        frames.append(b[i+4:i+3+n].decode('ascii'));i+=4+n
    i=4+(i-4+7)//8*8
    assert len(b)==i+(7+36+6+36)*8
    val=np.array(struct.unpack_from('<7d',b,i));assert np.isfinite(val).all() and abs(np.linalg.norm(val[3:])-1)<1e-10
    cov=list(struct.unpack_from('<36d',b,i+56));T=np.eye(4);T[:3,:3]=Rotation.from_quat(val[3:]).as_matrix();T[:3,3]=val[:3]
    return sec*10**9+ns,frames,T,cov
def norm_cfg(path):
    c=yaml.safe_load(path.read_text());a=c['/rtk_hf_estimator']['ros__parameters']['adapter'];return c,a
def recover(archive,live,prior,out,policy):
    assert policy in POLICIES
    L=receipt.read(H/'ARTIFACT_LOCK.json')
    receipt.tree(L[f'map3-A1-{policy}-evidence'],archive)
    receipt.tree(receipt.read(U/'map2e/ARTIFACT_LOCK.json')['input'],live)
    receipt.tree(receipt.read(U/'map2f/ARTIFACT_LOCK.json')['G-anchor-input'],prior)
    orig=archive/'arm';native=archive/'prepared/live/run'
    ex=p.read(orig/'execution.json');assert ex['estimator_exit']==ex['player_exit']==0 and ex['estimator_alive'] and ex['wall_s']>=P['full_duration_s']
    assert p.read(archive/'runtime-before/runtime-binaries.json')==p.read(archive/'runtime-after/runtime-binaries.json')
    before=p.read(archive/'runtime-before/runtime-binaries.json')
    assert len(before['linked_objects'])==147
    old=p.read(live/'bag-input.json');old_g=p.read(prior/'input.json');q=p.read(orig/'bag-input.json')
    live_rows=list(p.rows(live/'bag'));prior_rows=list(p.rows(prior/'bag'))
    assert p.fingerprint(live_rows)==old and p.fingerprint(prior_rows)==old_g
    grow=[x for x in prior_rows if x[0]==GNSS];priority={IMU:0,LIO:1,ANCHOR:2,GNSS:3,SCAN:4}
    combined=sorted(live_rows+grow,key=lambda x:(x[1],priority[x[0]]))
    assert q==p.fingerprint(combined) and p.read(orig/'original-live-bag-input.json')==old
    assert set(q)==set(old)|{GNSS} and all(q[k]==v for k,v in old.items()) and q[GNSS]==old_g[GNSS]
    del live_rows,prior_rows,combined,grow
    src=p.read(orig/'source.json');oldsrc=p.read(prior/'source.json');assert src['arm']=='J050' and src['gnss_rows']==oldsrc['gnss_rows'] and src['eligible_gnss_ns']==oldsrc['eligible_gnss_ns']
    assert src['source_bootstrap']==oldsrc['source_bootstrap'] and p.read(orig/'plan.json')==P==p.read(prior/'plan.json')
    assert p.sha(orig/'core.yaml')==p.sha(live/'core.yaml')==p.sha(prior/'core.yaml') and p.sha(orig/'georef.json')==p.sha(prior/'georef.json')
    cfg,act=norm_cfg(orig/'adapter.yaml');base,ba=norm_cfg(live/'adapter.yaml');oldcfg,oa=norm_cfg(prior/'adapter.yaml')
    assert act['output_dir'].endswith('/evidence/prepared/live/run') and ba['output_dir']==act['output_dir']
    e=dict(ba,enable_gnss=True,joint_map_enu_mode='joint',joint_georef_sha256=oa['joint_georef_sha256'],joint_gnss_tape_sha256=oa['joint_gnss_tape_sha256'])
    assert act==e;base['/rtk_hf_estimator']['ros__parameters']['adapter']=e;assert cfg==base
    assert p.sha(orig/'georef.json')==act['joint_georef_sha256']
    # Exactly two disjoint output locations were archived. Preserve original
    # files, original adapter config and output provenance in the new receipt.
    assert not out.exists() and native.is_dir() and not (orig/'run/adapter_summary.json').exists()
    shutil.copytree(orig,out)
    d=out/'run';copied={}
    for file in sorted(native.iterdir()):
        assert file.is_file() and not (d/file.name).exists()
        shutil.copyfile(file,d/file.name);assert receipt.sha(file)==receipt.sha(d/file.name)
        copied[file.name]=receipt.sha(file)
    assert len(copied)==26,(len(copied),copied.keys())
    p.write(out/'RECOVERY.json',dict(source_run=52529138243,source_policy=policy,source_artifact_id=L[f'map3-A1-{policy}-evidence']['artifact']['id'],
        archived_native_output_rel='prepared/live/run',archived_callback_output_rel='arm/run',copied_native_sha256=copied,native_replay_repeated=False,
        exact_reconstructed_bag_fingerprint=q,runtime_before_after_identical=True,original_output_directory=act['output_dir'],query_truth_read=False))
    audit(out,policy)
def audit(o,policy,*,diagnostic_low_map_count=False):
    d=o/'run';q=p.read(o/'bag-input.json');cb=p.read(o/'producer-callbacks.json');src=p.read(o/'source.json')
    roster=p.read(o/'roster.json');expected=[x['source_ns'] for x in roster]
    assert cb['imu']==q[IMU]['header_ns'] and cb['lio']==q[LIO]['header_ns']
    assert cb['scan']==expected==q[SCAN]['header_ns'] and cb['anchor']==[P['bootstrap_ns']] and not cb['pending'] and not cb['inflight']
    rows=[json.loads(x) for x in (d/'producer.jsonl').open()];assert len(rows)==len(expected)==562 and sorted(x['source_ns'] for x in rows)==expected
    sent=[x for x in rows if x['reason']=='published'];ts=[x['source_ns'] for x in sent];assert ts==sorted(set(ts))
    for x in sent:
        assert x['seed_lio_ns']==x['source_ns'] and 0<=x['source_age_ms']<=400 and x['callback_to_decision_ms']<=400
        assert x['geometry']['reason']=='accepted'
        cdr=base64.b64decode(x['published_cdr_b64'],validate=True);assert sha(cdr)==x['published_cdr_sha256']
        t,fr,T,cov=decode_cdr(cdr);assert t==x['source_ns'] and fr==['prior_map','imu']
        assert np.max(abs(T-np.array(x['T_map_imu'])))<1e-10 and cov==[.25 if i in (0,7,14) else .04 if i in (21,28,35) else 0. for i in range(36)]
        if policy=='K12-MS-guard' and x['geometry']['route']=='MS-fallback':assert x['geometry']['primary_reason']=='support' and x['geometry']['split']['passed']
    inp={k:v for k,v in q.items() if k!=SCAN};inp[MAP]=dict(count=len(ts),header_ns=ts,producer_cdr_stream_sha256=sha(''.join(x['published_cdr_sha256'] for x in sent).encode()))
    # The failed workflow already passed these checks and wrote input/source receipts.
    assert p.read(o/'input.json')==inp
    ms=[dict(source_ns=x['source_ns'],record=dict(measurement=dict(position_m=x['position_m']))) for x in sent]
    assert src['map_rows']==ms
    f.s.audit(o,diagnostic_low_map_count=diagnostic_low_map_count);jr=p.read(o/'report.json');(o/'report.json').rename(o/'joint_contract.json')
    if diagnostic_low_map_count:assert jr['diagnostic_low_map_count'] and not jr['map_count_screen_pass']
    summary=p.read(d/'adapter_summary.json');buf,mx=f.factor_audit(d,summary)
    W,accepted,events,stats=f.map_audit(o,summary,buf,src,dict(P,clean_map_count=len(ts)))
    E=np.array(jr['T_enu_world']);assert np.max(abs(E-np.array(p.read(o/'georef.json')['T_enu_map'])@W))<1e-8
    tr=f.traj(d/'hf_local.tum');glob=f.traj(d/'traj_online.txt');lio=f.traj(d/'lio_local.tum')
    assert len(tr)>11000 and tr[-1,0]-tr[0,0]>P['full_duration_s']-3 and np.max(np.diff(tr[:,0]))<.2
    assert len(lio)==5867 and summary['lio_submitted']==5864 and summary['global_samples']==len(glob) and glob[-1,0]>=tr[-1,0]-.2
    f.verify_global(tr,glob,E)
    life=f.s.csvrows(d/'joint_gnss_lifecycle.csv');gs=[int(x['source_ns']) for x in life if x['event']=='submit']
    assert [int(x['source_ns']) for x in life if x['event']=='recovery_wait']==P['recovery_wait_ns']
    assert summary['gnss_admitted']==1118 and summary['joint_input_rejected']==0 and summary['joint_terminal_rejected']==1
    assert len(gs)>=.98*1117 and set(gs).issubset(set(src['eligible_gnss_ns'][:-1])) and P['terminal_fix_ns'] not in gs
    gap=P['largest_fixed_gap'];a,b=gap['previous_source_ns'],gap['source_ns']
    assert not any(a<t<b for t in gs)
    rec=[t for t in gs if t>=b];assert rec and abs(rec[0]-(b+200_000_000))<=1000
    gapmaps=sum(a/1e9<float(x['epoch'])<b/1e9 for x in accepted)
    np.savetxt(o/'fixed_enu_base.tum',f.transformed(tr[np.searchsorted(tr[:,0],glob[:,0])],E),fmt='%.9f')
    def stat(v):
        v=np.asarray(v,float);return dict(n=len(v),p95=float(np.quantile(v,.95)),max=float(v.max()))
    steps=np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1);tm=tr[1:,0];recovery=steps[(tm>=b/1e9)&(tm<=b/1e9+5.)]
    assert len(recovery)>80
    report=dict(stage='Map-3-A1-R1',native_replay_repeated=False,source_run=52529138243,policy=policy,passed=True,source_identity=p.read(o/'joint-input.json'),T_map_world=W.tolist(),T_fixed_enu_world=E.tolist(),
        actual_graph_factors={k:len(buf[k]) for k in ('LioAbsolute','GNSS_fixed','MapAbsolute')},map_events=events,map_innovation=stats,
        producer_published=len(sent),producer_decisions=dict(C.Counter(x['reason'] for x in rows)),map_factors_inside_largest_fixed_gap=gapmaps,
        graph_association_max_s=mx,gnss_lifecycle=jr['events'],gnss_innovation_m=jr['gnss_innovation_m'],first_postgap_factor_ns=rec[0],
        all_source_scans=len(expected),coverage_screen_pass=len(sent)>=.8*len(expected) and len(accepted)>=.9*len(sent) and len(accepted)>=.75*len(expected),
        compute_ms=stat([x['compute_ms'] for x in rows if 'compute_ms' in x]),source_age_ms=stat([x['source_age_ms'] for x in sent]),
        raw_step_m=stat(steps),postgap_first_5s_step_m=stat(recovery),online_map_matcher=True,hf_feedback=False,query_truth_read=False,
        formal_accuracy_admission=False,covariance_qualified=False,promotion=False)
    if diagnostic_low_map_count:
        assert 0<len(buf['MapAbsolute'])<20 and not report['coverage_screen_pass']
        report.update(stage='Map-3-C1-low-coverage-recovery',source_run=52552726441,
            diagnostic_only=True,original_map_count_screen_pass=False,integrity_only=True)
    p.write(o/'JOINT-report.json',report);print(json.dumps(report,indent=2),flush=True)

if __name__=='__main__':recover(*map(Path,sys.argv[1:5]),sys.argv[5])
