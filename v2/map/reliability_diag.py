"""C1: deterministic packet faults and strict state/observation invariants.
The matcher receives no historical/reference trajectories, no fault labels, and no GNSS.
"""
import argparse,csv,math,os,shutil,zipfile
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import offline_yaw_diag as yaw
import support as old
from native import digest,read,require,write
from map_checkpoint import gh_download
from seed_diag import holdout

HERE=Path(__file__).resolve().parent
REQ=HERE/'a2b2c1-request.json'
PRIOR_BASE='evidence/v2-map-yaw/'
POSE_KEYS=('x','y','z','qx','qy','qz','qw')

def save_pcd(path,x):
    x=np.asarray(x,dtype='<f4')
    require(x.ndim==2 and x.shape[1]==3 and len(x)>=50 and np.isfinite(x).all(),'invalid derived PCD')
    h=('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
       f'WIDTH {len(x)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(x)}\nDATA binary\n')
    path.write_bytes(h.encode()+x.tobytes())

def plane_mask(x,idx,spec):
    # Only scan coordinates enter RANSAC; no map or evaluator pose.
    x=old.voxel(x,.2);rng=np.random.default_rng(spec['rng_seed']+idx);best=np.array([],dtype=int)
    for _ in range(spec['ransac_trials']):
        a,b,c=x[rng.choice(len(x),3,replace=False)];n=np.cross(b-a,c-a);norm=np.linalg.norm(n)
        if norm<1e-6:continue
        mask=np.flatnonzero(np.abs((x-a)@(n/norm))<=spec['plane_tolerance_m'])
        if len(mask)>len(best):best=mask
    require(len(best)>=100,'no sufficiently populated plane mask')
    v=x[best];eig=np.linalg.eigvalsh(np.cov(v.T))
    return v,dict(points=len(v),source_voxel_points=len(x),cov_eigenvalues=eig.tolist(),min_max_ratio=float(eig[0]/eig[-1]))

def make_variants(root,r):
    dense=root/'input/packets';variants=root/'input/variants';variants.mkdir()
    original=[l.split() for l in (dense/'packets.txt').read_text().splitlines()]
    require(len(original)==59,'packet count')
    receipt={}
    for arm,spec in r['arms'].items():
        d=variants/arm;d.mkdir();idxs=spec['indices'];require(len(set(idxs))==len(idxs) and all(5<=i<59 for i in idxs),'startup cannot be faulted')
        affected={};manifest=[]
        for i,row in enumerate(original):
            name=row[0];src=dense/name;dst=d/name;new_name=name
            if i not in idxs:shutil.copyfile(src,dst)
            elif spec['fault']=='missing':new_name='-';affected[str(i)]={'cloud_present':False}
            elif spec['fault']=='stale_scan':
                source=original[spec['source_index']][0];shutil.copyfile(dense/source,dst)
                affected[str(i)]={'source_index':spec['source_index'],'cloud_sha256':digest(dst)}
            elif spec['fault']=='sparse':
                x=old.voxel(old.pcd(src),.2);n=spec['max_points'];require(len(x)>=n,'sparse input')
                save_pcd(dst,x[np.linspace(0,len(x)-1,n,dtype=int)])
                affected[str(i)]={'source_voxel_points':len(x),'injected_points':n}
            elif spec['fault']=='plane_mask':
                x,m=plane_mask(old.pcd(src),i,spec);save_pcd(dst,x);affected[str(i)]=m
            elif spec['fault']=='translation':
                save_pcd(dst,old.pcd(src)+np.array(spec['offset_m']));affected[str(i)]={'applied_offset_m':spec['offset_m']}
            else:raise ValueError('unknown fault')
            manifest.append(' '.join([new_name,*row[1:]]))
            if i not in idxs:require(digest(src)==digest(dst),'clean packet changed')
        (d/'packets.txt').write_text('\n'.join(manifest)+'\n')
        require([l.split()[1:] for l in (d/'packets.txt').read_text().splitlines()]==[v[1:] for v in original],'local pose/timestamp changed')
        receipt[arm]={'fault':spec,'affected':affected,**old.hashes(d)}
    return receipt

def prior_receipts(root,out,r,archives=None):
    p=root/'private';paths={}
    for k in ('prior_compact','prior_raw'):
        spec=r[k];path=p/(k+'.zip') if archives is None else archives/(str(spec['id'])+'.zip')
        if archives is None:gh_download(os.environ['GITHUB_REPOSITORY'],spec['id'],path,spec['digest'])
        require('sha256:'+digest(path)==spec['digest'],'B2-B-R ZIP lock')
        paths[k]=path
    with zipfile.ZipFile(paths['prior_compact']) as c,zipfile.ZipFile(paths['prior_raw']) as z:
        def m(zip,n):return yaw.s.a1.member(zip,n,2*1024**2)
        q=__import__('json').loads(m(c,'qualification.json'))
        require(q['experiment_id']=='V2-P1-07-A2-B2-B' and q['diagnostic_complete'] and q['exact_artifact_reuse'] and q['seed_search_screen_pass'] and not q['promotion'],'B2-B gate not passed')
        require(q['holdout']['full_yaw']['geometry_accepts']==54 and q['arms']['full_yaw']['accepted']==59,'B2-B result lock')
        require(m(c,'prior-input-lock.json')==(out/'prior-input-lock.json').read_bytes() and digest(out/'prior-input-lock.json')==r['input_lock_sha256'],'exact old input lock')
        require(m(c,'qualification.json')==m(z,PRIOR_BASE+'qualification.json') and m(c,'yaw-search.json')==m(z,'raw-yaw/yaw-search.json'),'B2-B compact/raw mismatch')
        for src,dst in [('raw-yaw/yaw-seed.txt','yaw-seed.txt'),('raw-yaw/yaw-search.json','yaw-search.json'),('raw-yaw/full_yaw.csv','clean-reference.csv')]:
            (p/dst).write_bytes(m(z,src))
        require(digest(p/'yaw-seed.txt')==q['search']['seed_sha256']==r['seed_sha256'],'selected seed lock')
        stamps=list(yaw.s.parse_track(root/'input/packets/packets.txt',True))
        require(holdout(p/'clean-reference.csv',5)==q['holdout']['full_yaw'],'prior CSV lock')
        require(yaw.b.geom(p/'clean-reference.csv',stamps,'gravity')==q['arms']['full_yaw'],'prior matcher health lock')
    return q

def prepare(root,out,archives=None,old_archives=None):
    r=read(REQ)
    yaw.prepare(root,out,old_archives)
    q=prior_receipts(root,out,r,archives)
    variants=make_variants(root,r)
    write(out/'fault-injection.json',variants)
    write(out/'resolved-plan.json',dict(r,map_sha256=read(out/'prior-input-lock.json')['map_sha256'],source_packet_manifest=read(out/'prior-input-lock.json')['dense_receipt']['packet_manifest_sha256'],frozen_seed_sha256=r['seed_sha256'],clean_reference_sha256=digest(root/'private/clean-reference.csv'),replay_reused=True,hf_launched=False,gnss_replayed=False))
    write(out/'prior-b2b.json',dict(run=r['prior_run'],qualification=q,prior_compact=r['prior_compact'],prior_raw=r['prior_raw']))

def rows(path):
    with path.open() as f:return list(csv.DictReader(f))

def pose(row,prefix=''):
    a=np.array([float(row[prefix+k]) for k in POSE_KEYS]);require(np.isfinite(a).all() and abs(np.linalg.norm(a[3:])-1)<.002,'invalid pose')
    return a

def distance(a,b):
    return math.dist(a[:3],b[:3]),float((Rotation.from_quat(a[3:])*Rotation.from_quat(b[3:]).inv()).magnitude()*180/math.pi)

def compose(a,b):
    r=Rotation.from_quat(a[3:]);return np.r_[r.apply(b[:3])+a[:3],(r*Rotation.from_quat(b[3:])).as_quat()]

def state_checks(rs,track,gate,missing):
    require(len(rs)==len(track)==59 and [int(x['stamp_ns']) for x in rs]==list(track),'exact time association')
    prev=None
    for i,(row,local) in enumerate(zip(rs,track.values())):
        for k in ('accepted','candidate_valid','pre_geometry_accept','observation_valid'):require(row[k] in ('0','1'),'bad boolean')
        accepted=row['accepted']=='1';pre=row['pre_geometry_accept']=='1';obs=row['observation_valid']=='1';candidate=row['candidate_valid']=='1'
        count=int(row['plane_count']);ratio=float(row['plane_ratio']);require(0<=ratio<=1 and count>=0,'geometry metric')
        require(accepted==obs and (not pre or candidate) and accepted==(pre and count>=gate['plane_count_min'] and ratio>=gate['plane_ratio_min']),'geometry acceptance not applied')
        if accepted:
            require(float(row['overlap'])>=gate['overlap_min'] and 0<=float(row['rmse_m'])<=gate['rmse_max_m'] and float(row['shift_m'])<=gate['correction_max_m'] and float(row['angle_deg'])<=gate['correction_max_deg'] and row['reason']=='accepted','raw gate')
        transform=pose(row,'map_odom_');state=pose(row,'state_');d,ang=distance(compose(transform,np.array(local)),state)
        require(d<1e-7 and ang<1e-5,'state not map_odom * local')
        if accepted:
            d,ang=distance(pose(row),state);require(d<1e-7 and ang<1e-5,'accepted candidate/state mismatch')
        elif prev is not None:
            require(np.array_equal(transform,prev),'rejected observation modified transform')
        if i in missing:
            require(not accepted and not candidate and not pre and row['reason']=='forced_missing' and int(row['points'])==0 and int(row['registration_points'])==0 and float(row['fit_ms'])==0,'missing cloud processed')
        else:require(row['reason']!='forced_missing','unexpected missing row')
        prev=transform

def evaluate(root,out):
    r=read(REQ);lock=read(out/'prior-input-lock.json');receipt=read(out/'fault-injection.json')
    require(old.hashes(root/'input/packets')==lock['dense_receipt'] and digest(root/'input/map.pcd')==lock['map_sha256'] and digest(root/'input/yaw.txt')==r['seed_sha256'],'immutable source')
    track=yaw.s.parse_track(root/'input/packets/packets.txt',True)
    reference=rows(root/'private/clean-reference.csv');allrows={}
    for arm,spec in r['arms'].items():
        d=root/'input/variants'/arm
        require(old.hashes(d)=={k:receipt[arm][k] for k in ('packet_manifest_sha256','cloud_sha256')},'variant mutated')
        data=rows(root/'results'/(arm+'.csv'));state_checks(data,track,r['gate'],set(spec['indices']) if spec['fault']=='missing' else set());allrows[arm]=data
    clean=allrows['clean']
    delta=[distance(pose(a,'state_'),pose(b)) for a,b in zip(clean,reference)]
    max_pos=max(d for d,_ in delta);max_ang=max(a for _,a in delta)
    clean_pass=sum(x['accepted']=='1' for x in clean)==r['clean_regression']['accepts'] and max_pos<=r['clean_regression']['max_m'] and max_ang<=r['clean_regression']['max_deg']
    arms={}
    for arm,spec in r['arms'].items():
        data=allrows[arm];fault=set(spec['indices']);acc=[i for i,x in enumerate(data) if x['accepted']=='1'];false=[i for i in acc if i in fault]
        base=dict(packets=len(data),accepted=len(acc),fault_packets=len(fault),false_accepts=len(false),false_accept_indices=false,
          geometry_gate_rejects=sum(x['pre_geometry_accept']=='1' and x['accepted']=='0' for x in data),reasons=dict(Counter(x['reason'] for x in data)),
          nonfault_accept_fraction=sum(i not in fault for i in acc)/(59-len(fault)),
          max_transform_deviation_m=max(distance(pose(x,'state_'),pose(y,'state_'))[0] for x,y in zip(data,clean)))
        if fault:
            next_i=next((i for i in acc if i>max(fault)),None);lag=None if next_i is None else next_i-max(fault)
            dd=[] if next_i is None else [distance(pose(data[i],'state_'),pose(clean[i],'state_')) for i in range(next_i,59)]
            dm=max((v[0] for v in dd),default=None);da=max((v[1] for v in dd),default=None)
            rec=r['recovery'];passed=not false and lag is not None and lag<=rec['max_packets_after_fault'] and base['nonfault_accept_fraction']>=rec['nonfault_accept_fraction_min'] and dm<=rec['max_post_recovery_delta_to_clean_m'] and da<=rec['max_post_recovery_delta_to_clean_deg']
            base.update(recovery_packets=lag,max_post_recovery_delta_to_clean_m=dm,max_post_recovery_delta_to_clean_deg=da,screen_pass=bool(passed))
        else:base['screen_pass']=bool(clean_pass)
        arms[arm]=base
    # Healthy sparse clouds should exercise the actual geometry reject path.
    exercised=arms['sparse']['geometry_gate_rejects']>0
    screen=bool(clean_pass and exercised and all(x['screen_pass'] for x in arms.values()))
    q=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,clean_regression=dict(max_position_m=max_pos,max_angle_deg=max_ang,screen_pass=bool(clean_pass)),
          arms=arms,geometry_gate_exercised=exercised,fault_injection_screen_pass=screen,
          state_invariant_pass=True,source_integrity_pass=True,profile_b_qualified=False,independent_accuracy=False,promotion=False,
          comparison_scope='same-sequence B2-B clean estimated trajectory, not independent truth; stale/planar injected faults are adversarial diagnostics; no HF or ROS online timing')
    write(out/'qualification.json',q)
    print(__import__('json').dumps(q,indent=2),flush=True)

def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['prepare','evaluate']);p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--archives',type=Path);p.add_argument('--old-archives',type=Path);x=p.parse_args();x.out.mkdir(parents=True,exist_ok=True)
    if x.action=='prepare':prepare(x.root,x.out,x.archives,x.old_archives)
    else:evaluate(x.root,x.out)
if __name__=='__main__':main()
