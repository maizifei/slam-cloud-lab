"""C2: startup perturbations and offline atomic map-observation audit.
Only original five startup scans plus frozen map are visible to the search role.
"""
import argparse,json,math,os,zipfile
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import offline_yaw_diag as yaw
import reliability_diag as c1
import support as old
from native import digest,read,require,write
from map_checkpoint import gh_download
from yaw_search import execute,solve,wrap,rz
from startup_guard import approve,decision
from map_observation_contract import record,validate,canonical_stamp
HERE=Path(__file__).resolve().parent
REQ=HERE/'a2b2c2-request.json'
BASE='evidence/v2-map-reliability/'
SEARCH=HERE/'a2b2b-request.json'

def prepare(root,out,archives=None,old_archives=None,b2b_archives=None):
    r=read(REQ);yaw.prepare(root,out,old_archives)
    b2b=c1.prior_receipts(root,out,read(c1.REQ),b2b_archives)
    p=root/'private';files={}
    for k in ('prior_compact','prior_raw'):
        a=r[k];f=p/('c1-'+k+'.zip') if archives is None else archives/(str(a['id'])+'.zip')
        if archives is None:gh_download(os.environ['GITHUB_REPOSITORY'],a['id'],f,a['digest'])
        require('sha256:'+digest(f)==a['digest'],'C1 exact archive lock');files[k]=f
    with zipfile.ZipFile(files['prior_compact']) as z,zipfile.ZipFile(files['prior_raw']) as raw:
        m=yaw.s.a1.member
        require(len(z.namelist())==13 and all(m(z,n)==m(raw,BASE+n) for n in z.namelist()),'C1 compact/raw identity')
        q=json.loads(m(z,'qualification.json'));require(q['experiment_id']=='V2-P1-07-A2-B2-C1' and q['diagnostic_complete'] and q['fault_injection_screen_pass'] and q['state_invariant_pass'] and q['source_integrity_pass'] and not q['promotion'],'C1 not qualified')
        require(m(z,'prior-input-lock.json')==(out/'prior-input-lock.json').read_bytes() and digest(out/'prior-input-lock.json')==r['input_lock_sha256'],'source lock')
        (p/'fault-injection.json').write_bytes(m(z,'fault-injection.json'));(p/'c1-results').mkdir()
        for arm,a in q['arms'].items():
            require(a['screen_pass'] and a['false_accepts']==0,'C1 arm gate')
            (p/'c1-results'/(arm+'.csv')).write_bytes(m(raw,'raw-reliability/'+arm+'.csv'))
    original=list(map(float,(root/'input/prior.txt').read_text().split()));d=root/'input/startup-priors';d.mkdir()
    hashes={}
    for name,case in r['cases'].items():
        require(name.isidentifier(),'case name')
        prior=[original[i]+case['offset_xyz_m'][i] for i in range(3)]+[0.,0.,wrap(original[5]+case['offset_yaw_deg'])]
        f=d/(name+'.txt')
        if case['offset_xyz_m']==[0,0,0] and case['offset_yaw_deg']==0:f.write_bytes((root/'input/prior.txt').read_bytes())
        else:f.write_text(' '.join(map(str,prior))+'\n')
        hashes[name]=digest(f)
    write(out/'prior-c1.json',dict(run=r['prior_run'],qualification=q,artifacts={k:r[k] for k in files}))
    write(out/'resolved-plan.json',dict(r,prior_hashes=hashes,search_request_sha256=digest(SEARCH),map_sha256=read(out/'prior-input-lock.json')['map_sha256'],frozen_clean_seed_sha256=b2b['search']['seed_sha256'],replay_reused=True,gnss_replayed=False,hf_launched=False))

def ambiguous_fixture(r):
    # Two genuine indistinguishable synthetic hypotheses; this does not use real truth.
    rng=np.random.default_rng(22);xyz=rng.uniform(-.4,.4,(150,3))
    target=np.vstack([xyz+[-1.5,0,0],xyz+[1.5,0,0]])
    q=solve(cKDTree(target),xyz,[0]*6,0,r);ok,reason=decision(q,r)
    require(not ok and reason=='ambiguous' and q['best']['support_0p5']>=r['min_startup_support'],'ambiguity fixture did not reject')
    return dict(approved=ok,reason=reason,best=q['best'],distinct_runner_up=q['distinct_runner_up'],margin=q['distinct_margin'],synthetic=True)

def worker(root):
    # No historical/holdout input passed into either search or approval.
    r=read(SEARCH);p=root/'input';out=root/'startup-results'
    for prior in sorted((p/'startup-priors').glob('*.txt')):
        d=out/prior.stem;execute(p/'map.pcd',p/'startup',prior,d,r);approve(d,p/'map.pcd',p/'startup',prior,r)
    write(out/'ambiguity-fixture.json',ambiguous_fixture(r))

def contract(root,out):
    r=read(REQ);spec=r['observation_contract'];p=root/'private';track=yaw.s.parse_track(root/'input/packets/packets.txt',True);m=read(out/'map_manifest.json')
    source=read(p/'fault-injection.json');prior=read(out/'prior-c1.json')['qualification'];c=read(c1.REQ);counts={};raw=out/'observation-records.jsonl'
    with raw.open('w') as f:
        for arm,a in c['arms'].items():
            rs=c1.rows(p/'c1-results'/(arm+'.csv'));c1.state_checks(rs,track,c['gate'],set(a['indices']) if a['fault']=='missing' else set())
            n=0
            for i,(stamp,row) in enumerate(zip(track,rs)):
                sha=source[arm]['cloud_sha256'].get(f'scan-{i:04d}.pcd');rec=record(row,stamp,sha,m,spec)
                des=json.loads(json.dumps(rec,allow_nan=False));validate(des,spec);require(canonical_stamp(des['stamp_ns'])==stamp,'timestamp roundtrip')
                n+=int(rec['observation_valid']);f.write(json.dumps(dict(arm=arm,record=rec),sort_keys=True,allow_nan=False)+'\n')
            require(n==prior['arms'][arm]['accepted'],'C1 observation count changed')
            counts[arm]=dict(records=len(rs),valid_observations=n,rejected_status_only=len(rs)-n,hf_eligible=0)
    total=sum(x['records'] for x in counts.values());valid=sum(x['valid_observations'] for x in counts.values())
    require(total==413 and valid==378,'unexpected C1 counts')
    q=dict(schema=spec,contract_screen_pass=True,counts=counts,records=total,valid_observations=valid,rejected_status_only=total-valid,hf_eligible=0,
      exact_int64_roundtrip=True,source_frame_contract=True,accepted_candidate_not_propagated_state=True,covariance_qualified=False,records_sha256=digest(raw),scope='offline contract only; ROS time delivery and covariance calibration pending')
    write(out/'observation-contract.json',q);print(json.dumps(q,indent=2),flush=True)

def fixed_support(root,seed):
    p=root/'input';dense=p/'packets';track=yaw.s.parse_track(dense/'packets.txt',True);stamps=list(track)
    prior=list(map(float,seed.read_text().split()));first=track[stamps[0]];mat=Rotation.from_quat(first[3:]).as_matrix()
    rot=rz(prior[5]-math.degrees(math.atan2(mat[1,0],mat[0,0])));trans=np.array(prior[:3])-rot.apply(first[:3])
    tree=cKDTree(old.voxel(old.pcd(p/'map.pcd'),.2));seq=[l.split()[0] for l in (dense/'packets.txt').read_text().splitlines()]
    support=[]
    for i in range(5,len(stamps)):
        v=track[stamps[i]];x=old.voxel(old.pcd(dense/seq[i]),.2);pose=[*list(rot.apply(v[:3])+trans),*list((rot*Rotation.from_quat(v[3:])).as_quat())]
        support.append(old.support(tree,x,pose,[.5])[0])
    return dict(packets=len(support),median=float(np.median(support)),minimum=min(support))

def evaluate(root,out):
    r=read(REQ);spec=read(SEARCH);plan=read(out/'resolved-plan.json');lock=read(out/'prior-input-lock.json');p=root/'input';res=root/'startup-results'
    require(old.hashes(p/'packets')==lock['dense_receipt'] and old.hashes(p/'startup')==lock['startup_receipt'] and digest(p/'map.pcd')==lock['map_sha256'],'immutable source')
    baseline=list(map(float,(root/'private/yaw-seed.txt').read_text().split()));results={}
    for name,s in r['cases'].items():
        d=res/name;raw=read(d/'yaw-search.json');a=read(d/'startup-approval.json');prior=p/'startup-priors'/(name+'.txt')
        require(digest(prior)==plan['prior_hashes'][name],'prior mutated')
        ok,reason=decision(raw,spec);require(ok==a['approved'] and reason==a['reason'] and (d/'approved-seed.txt').exists()==ok,'approval inconsistent')
        require(raw['map_sha256']==lock['map_sha256'] and raw['packet_manifest_sha256']==lock['startup_receipt']['packet_manifest_sha256'] and raw['original_seed_sha256']==digest(prior),'proposal integrity')
        seed=list(map(float,(d/'yaw-seed.txt').read_text().split()));translation=math.dist(seed[:3],baseline[:3]);angle=abs(wrap(seed[5]-baseline[5]))
        support=fixed_support(root,d/'approved-seed.txt') if ok else None
        if ok:require(digest(d/'approved-seed.txt')==a['approved_seed_sha256']==raw['seed_sha256'],'approved seed changed')
        passed=ok==s['expect_approved'] and (not ok or (translation<=r['positive_check']['max_seed_translation_delta_m'] and angle<=r['positive_check']['max_seed_yaw_delta_deg'] and support['median']>=r['positive_check']['min_heldout_fixed_support_median']))
        results[name]=dict(expected_approval=s['expect_approved'],approved=ok,reason=reason,best=raw['best'],margin=raw['distinct_margin'],seed=seed,seed_delta_to_b2b_m=translation,seed_yaw_delta_to_b2b_deg=angle,heldout_fixed_support=support,wall_s=raw['wall_s'],screen_pass=bool(passed))
    ambiguity=read(res/'ambiguity-fixture.json');contract=read(out/'observation-contract.json')
    q=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,cases=results,ambiguity_fixture=ambiguity,startup_robustness_screen_pass=all(a['screen_pass'] for a in results.values()) and not ambiguity['approved'],
      offline_observation_contract_pass=contract['contract_screen_pass'],covariance_qualified=False,profile_b_qualified=False,independent_accuracy=False,promotion=False,scope='same-map startup capability only; no online HF, no independent accuracy')
    write(out/'qualification.json',q);print(json.dumps(q,indent=2),flush=True)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['prepare','worker','contract','evaluate']);ap.add_argument('--root',type=Path,required=True);ap.add_argument('--out',type=Path)
    ap.add_argument('--archives',type=Path);ap.add_argument('--old-archives',type=Path);ap.add_argument('--b2b-archives',type=Path);a=ap.parse_args()
    if a.action=='worker':worker(a.root)
    else:
        a.out.mkdir(parents=True,exist_ok=True)
        if a.action=='prepare':prepare(a.root,a.out,a.archives,a.old_archives,a.b2b_archives)
        elif a.action=='contract':contract(a.root,a.out)
        else:evaluate(a.root,a.out)
if __name__=='__main__':main()
