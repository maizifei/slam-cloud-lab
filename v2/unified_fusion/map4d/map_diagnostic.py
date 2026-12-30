"""Independent evaluator (reference) and causal shadow (NO reference).
No qualified physical map observation, no HF factors, no accuracy promotion."""
import collections,csv,sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent; U=H.parent
sys.path.insert(0,str(U/'map4c'))
from match import GuardModels,solve_guard,g,support,pose,read,write,sha
def quant(v):
    return np.quantile(v,[.05,.5,.95]).tolist() if len(v) else None
def dist(a,b):
    return dict(position_m=float(np.linalg.norm(a[:3,3]-b[:3,3])),rotation_deg=float(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude()*180/np.pi))
def setup(ds,case,native,old,mappath):
    r=read(old/'report.json'); assert r['dataset']==ds and r['map_case']==case and not r['promotion']
    assert sha(native/'roster.json')==r['roster_sha256'] and sha(mappath)==r['map_sha256']
    roster=read(native/'roster.json');rows=[json.loads(x) for x in (old/'matching.jsonl').open()]
    assert len(roster)==len(rows) and all(x['bin']==y['bin'] and x['stamp_ns']==y['stamp_ns'] for x,y in zip(roster,rows))
    m=GuardModels(mappath);assert m.stats()==r['model']
    return r,roster,rows,m
def data(native,x):
    fp=native/'pose_centered_scans'/x['centered_xyz_file'];assert sha(fp)==x['centered_xyz_sha256']
    z=np.fromfile(fp,dtype='<f4').reshape(-1,3).astype(float);assert len(z)==x['points'] and np.isfinite(z).all();return z
def write_rows(out,rows):
    out.mkdir(parents=True,exist_ok=True)
    with (out/'rows.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
def oracle(ds,case,native,old,mappath,evaluator,out):
    r,roster,rows,m=setup(ds,case,native,old,mappath)
    ref=evaluator/'reference.csv';man=read(evaluator/'manifest.json');assert man['dataset']==ds and man['map_sha256']=={'D03':'0934237c00731289ec0102b62ebd200fcd6fa18e7d9fd2811f40ddc107751c1d','D04':'d80854cdcb6c6cf7bbb57fa69e4ced11770bda6a154253b21781d0e757eace08'}[ds] and man['reference_sha256']==sha(ref)
    with ref.open() as f:rr=list(csv.DictReader(f))
    epoch=np.array([int(x['stamp_ns']) for x in rr],np.int64);assert np.all(np.diff(epoch)>0)
    v=np.array([[float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')] for x in rr]);E=np.array(r['anchor']['T_imu_lidar_nominal'])
    first=r['anchor']['seed_ns'];results=[]
    for x,y in zip(roster,rows):
        if not y['attempted']:continue
        t=x['stamp_ns'];i=int(np.searchsorted(epoch,t,'left'));z=dict(bin=x['bin'],stamp_ns=t,offset_s=(t-first)/1e9,fixed_status=y['status'])
        # Only interpolate a true bracket <= 150 ms; no extrapolation. Reference
        # convention remains a dataset prior, not a certified physical pose.
        if i<len(epoch) and epoch[i]==t:
            R=pose(v[i]);z['reference_bracket_ns']=0
        elif i==0 or i==len(epoch) or epoch[i]-epoch[i-1]>150_000_000:
            results.append(dict(z,reference_qualified=False));continue
        else:
            w=float((t-epoch[i-1])/(epoch[i]-epoch[i-1]));R=np.eye(4)
            R[:3,:3]=Slerp([0.,1.],Rotation.from_quat(v[i-1:i+1,3:]))([w]).as_matrix()[0];R[:3,3]=(1-w)*v[i-1,:3]+w*v[i,:3]
            z['reference_bracket_ns']=int(epoch[i]-epoch[i-1])
        T=R@np.linalg.inv(E);F=np.array(y['seed_T_map_imu']);raw=data(native,x);d=g.ds(raw)
        # Reference initialized path is explicitly offline oracle diagnostic.
        S,st=solve_guard(m,raw,T)
        z.update(reference_qualified=True,fixed_to_nominal_reference=dist(F,T),nominal_reference_support=support(m.model,d,T),
            fixed_seed_support=y['seed_support']['MS12-6'],oracle_match_status=st['reason'],oracle_match_geometry=st,
            oracle_result_to_reference=None if S is None else dist(S,T))
        if y['status']=='accepted':z['baseline_accepted_to_nominal_reference']=dist(np.array(y['T_map_imu']),T)
        results.append(z)
    q=[z for z in results if z['reference_qualified']];assert len(results)==r['attempted'] and q
    groups={}
    for name,sel in [('all',q),('first_60s',[z for z in q if z['offset_s']<60]),('after_60s',[z for z in q if z['offset_s']>=60]),('fixed_reject',[z for z in q if z['fixed_status']!='accepted'])]:
        groups[name]=dict(n=len(sel),fixed_near=quant([z['fixed_seed_support']['near_fraction'] for z in sel]),oracle_near=quant([z['nominal_reference_support']['near_fraction'] for z in sel]),
            fixed_planar=quant([z['fixed_seed_support']['plane_fraction'] for z in sel]),oracle_planar=quant([z['nominal_reference_support']['plane_fraction'] for z in sel]),
            seed_offset_m=quant([z['fixed_to_nominal_reference']['position_m'] for z in sel]),seed_offset_deg=quant([z['fixed_to_nominal_reference']['rotation_deg'] for z in sel]),
            oracle_dispositions=dict(collections.Counter(z['oracle_match_status'] for z in sel)),
            fixed_accepted_to_nominal_ref_m=quant([z['baseline_accepted_to_nominal_reference']['position_m'] for z in sel if 'baseline_accepted_to_nominal_reference' in z]))
    write_rows(out,results);report=dict(stage='Map-4-A4-oracle',dataset=ds,map_case=case,attempted=len(results),reference_qualified=len(q),
        groups=groups,reference_only_in_offline_evaluator=True,no_extrapolation=True,bracket_limit_ns=150_000_000,reference_frame_and_extrinsic_nominal_only=True,
        no_runtime_seed_export=True,hf_factor_admission=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',report);print(json.dumps(report,indent=2))
def causal(ds,case,native,old,mappath,out):
    r,roster,rows,m=setup(ds,case,native,old,mappath);anchor=r['anchor'];A=np.array(anchor['T_map_lio']);last=None;pending=[];results=[]
    delay=250_000_000  # fixed diagnostic scheduling assumption, not measured online latency
    for x,y in zip(roster,rows):
        if not y['attempted']:
            results.append(dict(bin=x['bin'],stamp_ns=x['stamp_ns'],status=y['status'],attempted=False));continue
        t=x['stamp_ns'];available=x['available_mono_ns']
        # Only completed, earlier accepted observations can update the transform.
        eligible=[p for p in pending if p[0]<t and p[1]<=available]
        if eligible:last=max(eligible,key=lambda p:p[0]);pending=[p for p in pending if p[0]>last[0]]
        L=pose(x['pose_xyzw']);F=A@L
        assert np.max(abs(F-np.array(y['seed_T_map_imu'])))<1e-8
        C=A if last is None else last[2];seed=C@L;raw=data(native,x);S,st=solve_guard(m,raw,seed)
        z=dict(bin=x['bin'],stamp_ns=t,attempted=True,status=st['reason'],fixed_status=y['status'],source_available_mono_ns=available,
            prior_accepted_ns=None if last is None else last[0],prior_available_ns=None if last is None else last[1],seed_T_map_imu=seed.tolist(),
            seed_support=support(m.model,g.ds(raw),seed),geometry=st,T_map_imu=None if S is None else S.tolist())
        if S is not None:pending.append((t,available+delay,S@np.linalg.inv(L)))
        if S is not None and y['status']=='accepted':z['difference_from_fixed_accepted']=dist(S,np.array(y['T_map_imu']))
        results.append(z)
    assert len(results)==len(rows) and sum(z['attempted'] for z in results)==r['attempted']
    after=[z for z in results if z['stamp_ns']>anchor['seed_ns']];accepted=[z['stamp_ns'] for z in results if z['status']=='accepted'];common=[z for z in results if 'difference_from_fixed_accepted' in z]
    report=dict(stage='Map-4-A5-causal-shadow',dataset=ds,map_case=case,attempted=r['attempted'],accepted=len(accepted),
        fixed_accepted=r['accepted'],common_accepted=len(common),newly_accepted=len(accepted)-len(common),lost_fixed_accepted=r['accepted']-len(common),
        paired_delta_m=quant([z['difference_from_fixed_accepted']['position_m'] for z in common]),paired_delta_deg=quant([z['difference_from_fixed_accepted']['rotation_deg'] for z in common]),
        dispositions=dict(collections.Counter(z['status'] for z in results)),postseed_outage_edge_inclusive_max_s=float(max(np.diff([anchor['seed_ns'],*accepted,after[-1]['stamp_ns']]))/1e9),
        fixed_outage_s=r['postseed_outage_edge_inclusive_max_s'],fixed_diagnostic_processing_delay_ms=250,
        no_per_frame_reference_access=True,source_geometry_not_certified=True,shadow_only=True,online_latency_not_measured=True,
        no_hf_factor_admission=True,formal_accuracy=False,promotion=False)
    write_rows(out,results);write(out/'report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':
    mode,ds,case,*a=sys.argv[1:]
    (oracle if mode=='oracle' else causal)(ds,case,*map(Path,a))
