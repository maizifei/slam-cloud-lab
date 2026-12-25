import os,json,pathlib,tempfile,subprocess,hashlib,sys
import numpy as np
from reference_audit import parse_tum
sys.path.insert(0,'v2/data/plugins')
from gdrive import config
P=pathlib.Path
def one(root,name):
    p=P(root)/name
    assert p.is_file(),(str(p),[str(x) for x in P(root).rglob(P(name).name)])
    assert p.stat().st_size>0,str(p)
    return p
lock=next(x for x in json.loads(P('v2/data/fpv2/c6-reference-locks.json').read_text())['files'] if x['path']=='ugv_transition00.txt')
with tempfile.TemporaryDirectory() as tmp:
    c=P(tmp)/'rclone.conf';c.touch(mode=0o600);c.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
    raw=subprocess.check_output(['rclone','--config',str(c),'--log-level','ERROR','cat','gdrive:FusionPortableV2_dataset_release/groundtruth/traj/ugv_transition00.txt'],timeout=120)
assert len(raw)==lock['bytes'] and hashlib.sha256(raw).hexdigest()==lock['sha256']
tr,ref=parse_tum(raw)
a=one('lio','v2-c6-e1r2-ugv_transition00/c6-replay/max_end/trajectory.tum')
qa=json.loads(one('lio','v2-c6-e1r2-ugv_transition00/c6-replay/qualification.json').read_text())
assert qa['sequence']=='ugv_transition00' and qa['arms']['max_end']['runtime_pass']
for root,arms in [('baseline',['B']),('fusion1',['C1']),('fusion2',['C2'])]:
    q=json.loads(one(root,'f2a2/qualification.json').read_text())
    for arm in arms: assert q['arms'][arm]['pass_runtime'] and q['arms'][arm]['association_gate'],(root,arm)
    print('qualified arms',root,arms,flush=True)
b=one('baseline','f2a2/B/hf_local.tum')
paths={'A':a,'B':b,'C1':one('fusion1','f2a2/C1/traj_online.txt'),'C2':one('fusion2','f2a2/C2/traj_online.txt')}
# Verify identical recorded LIO and IMU receipt streams across all three replay arms.
pair={}
for name in ('lio_local.tum','imu-receipt.txt'):
    files=[one('baseline','f2a2/B/'+name),one('fusion1','f2a2/C1/'+name),one('fusion2','f2a2/C2/'+name)]
    pair[name]=[hashlib.sha256(p.read_bytes()).hexdigest() for p in files]
assert all(len(set(v))==1 for v in pair.values()),pair
valid=np.ones(len(tr),dtype=bool);interp={}
for k,p in paths.items():
    t,x=parse_tum(p.read_bytes())
    i=np.clip(np.searchsorted(t,tr),1,len(t)-1)
    valid &= (tr>=t[0])&(tr<=t[-1])&(t[i]-t[i-1]<=250000000)
    interp[k]=x[i-1]+((tr-t[i-1])/(t[i]-t[i-1]))[:,None]*(x[i]-x[i-1])
y=ref[valid];ts=tr[valid];assert len(y)>100
def fit(x,y):
    u,_,v=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)));D=np.eye(3);D[-1,-1]=np.linalg.det(u@v);R=u@D@v
    return R,y.mean(0)-x.mean(0)@R
def metrics(e):
    return dict(rms_m=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),horizontal_rms_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical_rms_m=float(np.sqrt(np.mean(e[:,2]**2))),p95_m=float(np.percentile(np.linalg.norm(e,axis=1),95)))
out={}
n=len(y)//3
for k,x in interp.items():
    x=x[valid];R,t=fit(x,y);R0,t0=fit(x[:n],y[:n])
    out[k]={'full_se3':metrics(x@R+t-y),'first_third_aligned_heldout':metrics(x[n:]@R0+t0-y[n:])}
internal={}
for arm,root in [('B','baseline'),('C1','fusion1'),('C2','fusion2')]:
    d=P(root)/'f2a2'/arm
    import csv
    with (d/'optimized_state.csv').open() as f: states=list(csv.DictReader(f))
    with (d/'reference_alignment.csv').open() as f: align=list(csv.DictReader(f))
    logs=[l.split('HF_E2BR_ASSOC,',1)[1].split(',') for l in (d/'hf.log').read_text(errors='replace').splitlines() if 'HF_E2BR_ASSOC,' in l]
    internal[arm]=dict(state_rows=len(states),alignment_rows=len(align),first_state=states[0] if states else None,last_state=states[-1] if states else None,gnss_association_attempts=sum(a[0]=='GNSS_fixed' for a in logs),gnss_association_accepted=sum(a[0]=='GNSS_fixed' and a[-1].strip()=='1' for a in logs))
result=dict(internal=internal,reference_sha256=lock['sha256'],common_samples=len(y),common_span_s=float((ts[-1]-ts[0])/1e9),pair_hashes=pair,arms=out,formal_admission=False,scope='conditional position only; independent per-arm alignment; reference point and lever frame unverified; candidate lever fitted using same sequence GNSS')
# Split at last successfully associated GNSS observation, not last candidate.
from decimal import Decimal
accepted={}
for arm,root in [('C1','fusion1'),('C2','fusion2')]:
    accepted[arm]=[int(Decimal(a[1])*1000000000) for l in (P(root)/'f2a2'/arm/'hf.log').read_text(errors='replace').splitlines() if 'HF_E2BR_ASSOC,GNSS_fixed,' in l for a in [l.split('HF_E2BR_ASSOC,',1)[1].split(',')] if len(a)==6 and a[-1].strip()=='1']
assert accepted['C1']==accepted['C2'] and accepted['C1']
cut=max(accepted['C1']);train=ts<=cut;test=ts>cut
assert train.sum()>100 and test.sum()>100
result['outage']={'last_associated_gnss_ns':cut,'accepted_gnss':len(accepted['C1']),'fit_samples':int(train.sum()),'outage_samples':int(test.sum()),'outage_span_s':float((ts[-1]-cut)/1e9),'arms':{}}
for k,x in interp.items():
    x=x[valid];R,t=fit(x[train],y[train]);e=x@R+t-y
    result['outage']['arms'][k]={'fit':metrics(e[train]),'outage':metrics(e[test]),'endpoint_error_m':float(np.linalg.norm(e[-1])),'bins':[{ 'start_s':i,'end_s':i+60,'samples':int(m.sum()),**metrics(e[m])} for i in range(0,int((ts[-1]-cut)/1e9)+1,60) for m in [(ts>cut+i*1000000000)&(ts<=cut+(i+60)*1000000000)] if m.any()]}
P('f2a2-e.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
