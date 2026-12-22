"""Recover only frozen candidates, local poses and original IMU. Explicit diagnostic, no truth."""
import argparse,csv,hashlib,io,json,math,os,pathlib,subprocess,zipfile
import numpy as np
from c0a_prepare import prepare,archive,member,digest,read,write,REQ as C0A
from map_bridge_gate import Gate,require,stamp
HERE=pathlib.Path(__file__).resolve().parent
REQ=HERE/'a2c0b2-request.json'
def qmul(a,b):
    return np.r_[a[3]*b[:3]+b[3]*a[:3]+np.cross(a[:3],b[:3]),a[3]*b[3]-np.dot(a[:3],b[:3])]
def qcon(q):return q*np.array([-1,-1,-1,1])
def qrot(q,v):return qmul(qmul(q,np.r_[v,0]),qcon(q))[:3]
def qyaw(a):return np.array([0,0,math.sin(a/2),math.cos(a/2)])
def yaw(q):x,y,z,w=q;return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def angle(a,b):return math.degrees(2*math.acos(min(1,abs(float(np.dot(a,b))))))
def normq(q):
    q=np.array(q,dtype=float);require(abs(np.linalg.norm(q)-1)<.002,'invalid q');return q/np.linalg.norm(q)
def line(n,p,q):return ' '.join(map(str,[n,*p,*q]))+'\n'
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=pathlib.Path,required=True);ap.add_argument('--archives',type=pathlib.Path);a=ap.parse_args()
    out=a.out;out.mkdir(parents=True,exist_ok=True);r=read(REQ);c=read(C0A)
    def get(spec):
        p=(a.archives or out)/('c0b-'+str(spec['id'])+'.zip')
        if not a.archives:
            with p.open('wb') as f:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{spec['id']}/zip"],stdout=f,check=True)
        return p
    paths=[get(c[k]) for k in ('c2_compact','c2_raw','lio_raw')]
    prepare(paths,out)
    with archive(r['native'],get(r['native'])) as z:
        q=json.loads(member(z,'qualification.json'))
        require(q['synthetic_native_graph_pass'] and q['native_map_single_state_factors'] and not q['promotion'] and q['arms']['map_on']['map_buffered']==5 and q['arms']['map_off']['map_buffered']==0,'B1 native gate')
        native_sha=digest(member(z,'qualification.json'))
    with archive(r['imu'],get(r['imu'])) as z:
        data=member(z,'imu.csv');audit=json.loads(member(z,'input-audit.json'))
        require(digest(data)==r['imu_csv_sha256']==audit['imu_tape_sha256'] and audit['source_scale_to_si']==1 and audit['frame_id']=='livox_imu' and not audit['reference_read'] and not audit['gnss_payload_read'],'IMU tape integrity')
        require(audit['semantic_sha256']==read(HERE/'a2c0b1-request.json')['source']['imu_semantic_sha256'] and audit['full_imu_count']==119819,'original IMU semantics')
    imu=[];prev=0
    for row in csv.DictReader(io.StringIO(data.decode())):
        n=stamp(row['header_ns']);v=[float(row[k]) for k in ('ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps')]
        require(n>prev and all(map(math.isfinite,v)),'imu order/finite');prev=n;imu.append((n,v))
    require(len(imu)==audit['tape_count']==12017 and str(imu[0][0])==audit['first_header_ns'] and str(imu[-1][0])==audit['last_header_ns'],'tape extent')
    require(max(b[0]-a[0] for a,b in zip(imu,imu[1:]))==audit['max_gap_ns'],'gap')
    loc={};local=(out/'local.txt').read_bytes();require(digest(local)==r['local_sha256']==audit['local_pose_sha256'],'LIO receipt')
    for row in local.decode().splitlines():
        n,*vals=row.split();v=np.array(list(map(float,vals)));loc[stamp(n)]=(v[:3],normq(v[3:]))
    ns=list(loc);start=read(out/'startup.json');approved=start['input_end_ns']+r['delivery_delay_ns']
    with archive(c['c2_raw'],paths[1]) as z:
        seed=list(map(float,member(z,'raw-startup/nominal/approved-seed.txt').split()))
    # C1 gravity_seed: first packet position plus candidate yaw, using LIO gravity orientation.
    require(len(seed)==6 and seed[3:5]==[0.,0.],'seed convention')
    p0,q0=loc[start['stamps_ns'][0]];pa,qa=loc[start['input_end_ns']]
    qmo=qyaw(math.radians(seed[5])-yaw(q0));pmo=np.array(seed[:3])-qrot(qmo,p0)
    pmi=pmo+qrot(qmo,pa);qmi=qmul(qmo,qa)
    early=np.array([v for n,v in imu if n<=approved]);lim=r['limits']
    macc=early[:,:3].mean(axis=0);grav=qrot(qmi,macc/np.linalg.norm(macc))
    static=dict(displacement_m=max(float(np.linalg.norm(p-p0)) for n,(p,q) in loc.items() if n<=start['input_end_ns']),rotation_deg=max(angle(q,q0) for n,(p,q) in loc.items() if n<=start['input_end_ns']),gyro_median_radps=float(np.median(np.linalg.norm(early[:,3:],axis=1))),acc_norm_std_mps2=float(np.std(np.linalg.norm(early[:,:3],axis=1))),gravity_angle_deg=math.degrees(math.acos(float(np.clip(grav[2],-1,1)))))
    for k,v in static.items():require(v<=lim['static_'+k if 'gravity' not in k else k],f'static gate {k}={v}')
    require(imu[0][0]<start['input_end_ns']<approved<ns[-1] and imu[-1][0]>ns[-1]+r['delivery_delay_ns'],'causal coverage')
    (out/'seed.txt').write_text(f'{imu[0][0]} {approved} {start["input_end_ns"]}\n'+line(0,pmo,qmo)+line(0,pmi,qmi)+line(0,pa,qa))
    (out/'imu.txt').write_text(''.join(' '.join(map(str,[n,*v]))+'\n' for n,v in imu))
    rows={};counts={}
    for row in (out/'records.jsonl').read_text().splitlines():
        x=json.loads(row);rows.setdefault(x['arm'],[]).append(x['record'])
    for arm,plan in r['arms'].items():
        g=Gate(c,enable_diagnostic=True);records=[];reasons={}
        if plan['source'] is not None:
            for i,x in enumerate(rows[plan['source']]):
                n=stamp(x['stamp_ns']);res=g.process(x,n+r['delivery_delay_ns'],n)
                reasons[res['reason']]=reasons.get(res['reason'],0)+1
                if i==4:g.approve(start['receipt'],approved,start['input_end_ns'])
                if res['reason']=='diagnostic_pose':
                    p=res['pose'];records.append(line(n,p['position_m'],normq(p['orientation_xyzw'])))
        require(len(records)==plan['observations'],f'{arm} gate counts: {reasons}')
        (out/(arm+'.txt')).write_text(''.join(records));counts[arm]=reasons
    result=dict(experiment_id=r['experiment_id'],prior_native_qualification_sha256=native_sha,source_imu_audit=audit,static_checks=static,approval_time_ns=str(approved),approval_source_ns=str(start['input_end_ns']),seed_map_odom=[*pmo,*qmo],seed_map_imu=[*pmi,*qmi],local_after_approval=sum(n>approved for n in ns),arm_reasons=counts,diagnostic_only=True,reference_read=False,gnss_enabled=False,request=r)
    write(out/'source-receipt.json',result);print(json.dumps(result),flush=True)
if __name__=='__main__':main()
