import os,json,pathlib,tempfile,subprocess,hashlib,sys
import numpy as np
from reference_audit import parse_tum
sys.path.insert(0,'v2/data/plugins')
from gdrive import config
P=pathlib.Path
locks={x['path']:x for x in json.loads(P('v2/data/fpv2/c6-reference-locks.json').read_text())['files']}
results={}
with tempfile.TemporaryDirectory() as tmp:
    c=P(tmp)/'rclone.conf';c.touch(mode=0o600);c.write_text(config(os.environ.pop('DRIVE_CONFIG'),'gdrive'))
    for d in sorted(P('prior').glob('*/c6-replay')):
        q=json.loads((d/'qualification.json').read_text());seq=q['sequence'];name=seq+'.txt';lock=locks[name]
        p=subprocess.run(['rclone','--config',str(c),'--log-level','ERROR','cat','gdrive:FusionPortableV2_dataset_release/groundtruth/traj/'+name],capture_output=True,timeout=120)
        assert p.returncode==0,'reference fetch failed'
        raw=p.stdout;assert len(raw)==lock['bytes'] and hashlib.sha256(raw).hexdigest()==lock['sha256']
        tr,ref=parse_tum(raw)
        arms={k:parse_tum((d/k/'trajectory.tum').read_bytes()) for k in ('max_start','max_end')}
        # Common reference timestamps; no extrapolation or interpolation across gaps.
        valid=np.ones(len(tr),dtype=bool);interp={}
        for k,(t,x) in arms.items():
            i=np.clip(np.searchsorted(t,tr),1,len(t)-1)
            valid &= (tr>=t[0])&(tr<=t[-1])&(t[i]-t[i-1]<=250000000)
            interp[k]=x[i-1]+((tr-t[i-1])/(t[i]-t[i-1]))[:,None]*(x[i]-x[i-1])
        y=ref[valid];assert len(y)>10,'insufficient common support'
        r=dict(reference_sha256=lock['sha256'],reference_rows=len(tr),common_samples=len(y),common_fraction=float(valid.mean()),reference_constant_quaternion=lock['constant_quaternion'],independent_accuracy=False,arms={})
        for k,x in interp.items():
            x=x[valid];u,_,v=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)));D=np.eye(3);D[-1,-1]=np.linalg.det(u@v);R=u@D@v;z=(x-x.mean(0))@R+y.mean(0);e=np.linalg.norm(z-y,axis=1)
            r['arms'][k]=dict(runtime_pass=q['arms'][k]['runtime_pass'],conditional_position_rms_m=float(np.sqrt(np.mean(e**2))),p95_m=float(np.percentile(e,95)),max_m=float(e.max()),rotation_deg=float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1)))))
        results[seq]=r;print(json.dumps({seq:r}))
assert len(results)==6
P('c6-e2b.json').write_text(json.dumps(dict(scope='conditional position comparison assuming common timestamp and metric reference coordinates; frame and independence unverified; no promotion',sequences=results),indent=2))
