"""Reference-only evaluation of two already-qualified full runs; no ROS, estimator or bag."""
import argparse,contextlib,json,os,sys,tempfile,zipfile,hashlib
from pathlib import Path
import numpy as np
import reference_audit as a
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent.parent))
sys.path.insert(0,str(HERE.parent/'plugins'))
from map_checkpoint import gh_download
import gdrive
REQ=HERE/'c4d1-request.json'
OLD=HERE/'c4c-request.json'
RETRY=HERE/'c4c-retry-request.json'
SOURCE=HERE/'c4b-retry-request.json'
def verify_request(r):
    old=a.read(OLD);retry=a.read(RETRY)
    a.require(r==dict(experiment_id='V2-P1-06-C4-D1',contract_key=old['contract_key'],retry_run=50799315428,
        retry_compact=dict(id=17439329141,digest='sha256:3c7d5fa0a0f3a6d4c0343fc90f7a2f8117727418d1ebfbd5a82ec81ee2e7fe12'),
        retry_raw=dict(id=17440590464,digest='sha256:9992257259798df64475e7ea1758b57d3fd9edd5e2aab4d6df018ee9e024a25f'),
        retained_run=retry['prior_run'],retained_compact=retry['compact'],retained_raw=retry['raw'],
        reference=dict(path='groundtruth/traj/ugv_transition01.txt',bytes=346543,md5='de7f89c94f3efc0b6e016d4d876671a1',sha256='cb1ba33fc3df91309aed7826f6d7d7a1dc47f5616a94eec3b49d9f3a6c0b742e'),
        comparison_grid_ns=100000000,prefix_alignment_ns=20000000000,sensitivity_prefix_ns=[40000000000,60000000000],max_interpolation_gap_ns=300000000,displacement_interval_ns=5000000000,min_secondary_singular_ratio=.01,promotion=False),'D1 scope')
def read_j(z,n):return json.loads(a.member(z,n))
def pose_inputs(r,archives):
    rc,rz,oc,oz=[archives[k] for k in ('retry_compact','retry_raw','retained_compact','retained_raw')]
    rq=read_j(rc,'replay/qualification.json');oq=read_j(oc,'replay/qualification.json')
    rp=read_j(rc,'replay/resolved-plan.json');op=read_j(oc,'replay/resolved-plan.json')
    a.require(rq['experiment_id']=='V2-P1-06-C4-C-R' and rq['qualification_pass'] and rq['arm_provenance']==dict(max_start='current run',max_end=r['retained_run']) and not rq['promotion'],'retry qualification')
    a.require(oq['experiment_id']=='V2-P1-06-C4-C' and not oq['qualification_pass'] and rq['arms']['max_end']==oq['arms']['max_end'] and oq['arms']['max_end']['runtime_pass'],'retained qualification')
    a.require(rp['retry_request']==a.read(RETRY) and rp['request']==op['request']==a.read(OLD),'plan requests')
    a.require(all(rp[k]==op[k] for k in ('configs','expected_delivery','qos_sha256')),'configuration or scan receipt drift')
    for plan in (rp,op):a.require(plan['input_manifest']['contract_key']==r['contract_key'],'contract drift')
    manifests=[read_j(z,'normalization/bundle-manifest.json') for z in (rc,oc)]
    sources=[read_j(z,'normalization/source-receipt.json') for z in (rc,oc)]
    cv=[read_j(z,'normalization/conversion.json') for z in (rc,oc)]
    for i,(z,m) in enumerate(zip((rc,oc),manifests)):
        n=read_j(z,'normalization/qualification.json')
        a.require(n['normalization_pass'] and n['reference_isolation_pass'] and n['contract_key']==r['contract_key'] and m['files']['reference/position_candidate.tum']==r['reference']['sha256'],'reference or normalization lock')
        a.require(cv[i]['semantic_readback_equal'] and cv[i]['source_ordered_sha256']==cv[i]['readback_ordered_sha256'],'conversion equality')
        a.require([x for x in sources[i]['files'] if x['path']==r['reference']['path']]==[r['reference']],'source reference lock')
    a.require(sources[0]==sources[1] and cv[0]['source_ordered_sha256']==cv[1]['source_ordered_sha256'],'raw source identity')
    for k,num in [('imu',37490),('lidar',3749)]:
        b=a.member(rz,'replay/expected_'+k+'.stamps');v=a.stamps(b)
        a.require(len(v)==num and a.seq_digest(v)==rp['expected_delivery'][k]['sha256'] and b==a.member(oz,'replay/expected_'+k+'.stamps'),'expected receipt lock')
        for z,arm in [(rz,'max_start'),(oz,'max_end')]:
            a.require(a.member(z,'replay/'+arm+'/'+k+'.stamps')==b and rq['arms'][arm]['runtime_pass'] and rq['arms'][arm]['delivery'][k]['exact_ordered_match'],'actual receipt lock')
    tracks={};receipts={}
    for z,arm in [(rz,'max_start'),(oz,'max_end')]:
        raw=a.member(z,'replay/'+arm+'/trajectory.tum');tracks[arm]=a.parse_tum(raw)
        a.require(len(tracks[arm][0])==rq['arms'][arm]['poses'],'trajectory count lock')
        receipts[arm]=dict(sha256=hashlib.sha256(raw).hexdigest(),poses=len(tracks[arm][0]))
    lock=read_j(rc,'replay/retained-arm-lock.json');a.require(receipts['max_end']['sha256']==lock['trajectory_sha256'],'retained pose SHA lock')
    return tracks,dict(qualification=rq,trajectory_receipts=receipts,reference=r['reference'],sources=sources[0]['provider'],source_semantic_sha256=cv[0]['source_ordered_sha256'])
def score_reference(path,tracks,r):
    raw=path.read_bytes();t,x=a.parse_tum(raw)
    q={tuple(l.split()[4:]) for l in raw.decode('utf-8-sig').splitlines() if l.strip() and not l.lstrip().startswith('#')}
    result=dict(rows=len(t),distinct_quaternion_rows=len(q),reference_path_length_numeric=float(np.linalg.norm(np.diff(x,axis=0),axis=1).sum()),reference_span_s=(int(t[-1])-int(t[0]))/1e9,reference_units_confirmed=False,reference_frame_confirmed=False,clock_confirmed=False,independence_confirmed=False,reference_pose_qualified=False,independent_accuracy_evaluated=False)
    for p in [r['prefix_alignment_ns'],*r['sensitivity_prefix_ns']]:
        key='primary_20s' if p==r['prefix_alignment_ns'] else 'sensitivity_'+str(p//10**9)+'s'
        try:
            result[key]=a.compare((t,x),tracks,dict(r,prefix_alignment_ns=p))
            result[key]['scope']='conditional unregistered position-only reference, assumed units m, same numeric timestamps, rigid prefix-only fit; not independent ATE or SE3 RPE'
        except ValueError as exc:result[key]=dict(available=False,reason=str(exc))
    return result
def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);x=p.parse_args()
    r=a.read(REQ);verify_request(r);out=x.out;out.mkdir(parents=True,exist_ok=True)
    report=dict(experiment_id=r['experiment_id'],runtime_pass=True,reference_audit_complete=False,independent_accuracy=False,gnss_observation_qualified=False,executable_catalog=False,promotion=False)
    stage='artifact_verification'
    try:
        with tempfile.TemporaryDirectory(prefix='fpv2-reference-') as td,contextlib.ExitStack() as stack:
            tmp=Path(td);ar={}
            for k in ('retry_compact','retry_raw','retained_compact','retained_raw'):
                spec=r[k];dst=tmp/(str(spec['id'])+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],spec['id'],dst,spec['digest']);ar[k]=stack.enter_context(zipfile.ZipFile(dst))
            tracks,receipt=pose_inputs(r,ar);a.write(out/'prior-input-lock.json',receipt);a.write(out/'resolved-plan.json',r)
            stage='reference_only_acquisition'
            def acquired(rows):a.write(out/'source-receipt.json',dict(provider='gdrive-rclone',files=rows))
            source=a.read(SOURCE)['source']
            files=gdrive.acquire(source,[r['reference']],tmp/'reference',os.environ.pop('GDRIVE_RCLONE_CONFIG'),acquired)
            stage='conditional_position_audit'
            value=score_reference(files[r['reference']['path']],tracks,r)
            a.write(out/'reference-audit.json',dict(experiment_id=r['experiment_id'],prior_runs=[r['retained_run'],r['retry_run']],**value))
            report.update(reference_audit_complete=True,primary_tracks_available={k:v.get('available',False) for k,v in value['primary_20s'].get('tracks',{}).items()})
    except Exception as exc:
        report.update(runtime_pass=stage!='artifact_verification',failure_stage=stage,failure_type=type(exc).__name__)
        raise
    finally:a.write(out/'qualification.json',report)
if __name__=='__main__':main()
