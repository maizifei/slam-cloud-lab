"""Assert exact source ZIPs and prepare a sensor-only replay fixture (no truth)."""
import argparse,collections,hashlib,json,os,pathlib,subprocess,zipfile
from map_bridge_gate import Gate,require,stamp
HERE=pathlib.Path(__file__).resolve().parent
REQ=HERE/'a2c0a-request.json'
BASE='evidence/v2-map-c2/'
def digest(b):return hashlib.sha256(b).hexdigest()
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,sort_keys=True,allow_nan=False)+'\n')
def member(z,n):
    require(z.namelist().count(n)==1 and z.getinfo(n).file_size<4*1024**2,'invalid member '+n)
    return z.read(n)
def archive(spec,path):
    require(digest(path.read_bytes())==spec['digest'].removeprefix('sha256:'),'ZIP SHA mismatch')
    return zipfile.ZipFile(path)
def prepare(paths,out):
    r=read(REQ);out.mkdir(parents=True,exist_ok=True)
    with archive(r['c2_compact'],paths[0]) as c,archive(r['c2_raw'],paths[1]) as z,archive(r['lio_raw'],paths[2]) as l:
        require(len(c.namelist())==11 and all(member(c,n)==member(z,BASE+n) for n in c.namelist()),'compact/raw mismatch')
        q=json.loads(member(c,'qualification.json'));oc=json.loads(member(c,'observation-contract.json'))
        require(q['experiment_id']=='V2-P1-07-A2-B2-C2' and q['diagnostic_complete'] and q['startup_robustness_screen_pass'] and q['offline_observation_contract_pass'] and not q['promotion'] and not q['covariance_qualified'],'C2 gate')
        require(oc['records']==413 and oc['valid_observations']==378 and oc['hf_eligible']==0,'C2 counts')
        require(digest(member(c,'prior-input-lock.json'))==r['input_lock_sha256'],'prior lock')
        raw=member(z,BASE+'observation-records.jsonl');local=member(l,'split-private/local.txt');packets=member(l,'split-private/dense/packets.txt')
        lock=json.loads(member(c,'prior-input-lock.json'))
        require(digest(raw)==oc['records_sha256']==r['records_sha256'] and digest(local)==r['local_pose_sha256']==lock['local_pose_sha256'] and digest(packets)==lock['dense_receipt']['packet_manifest_sha256'],'fixture SHA mismatch')
        a=json.loads(member(z,'raw-startup/nominal/startup-approval.json'));search=json.loads(member(z,'raw-startup/nominal/yaw-search.json'))
        require(digest(member(z,'raw-startup/nominal/approved-seed.txt'))==a['approved_seed_sha256']==search['seed_sha256']==r['startup_seed_sha256'] and a['approved'] and search['startup_screen_pass'],'approved seed')
        localtrack={};last=0
        for line in local.decode().splitlines():
            n,*p=line.split();i=stamp(n);require(i>last and len(p)==7,'LIO timestamp/shape');last=i;localtrack[i]=list(map(float,p))
        times=[]
        for line in packets.decode().splitlines():
            name,n,*p=line.split();i=stamp(n)
            require(name==f'scan-{len(times):04d}.pcd' and i in localtrack and localtrack[i]==list(map(float,p)),'same state receipt');times.append(i)
        require(len(localtrack)==581 and len(times)==59 and search['startup_stamps_ns']==times[:5],'real source state counts')
        arms=collections.defaultdict(list)
        for line in raw.splitlines():
            row=json.loads(line);rec=row['record'];arms[row['arm']].append(rec)
        require(set(arms)==set(oc['counts']),'arm membership')
        counts=collections.Counter()
        for arm,records in arms.items():
            require([stamp(x['stamp_ns']) for x in records]==times,'record/packet stamp mismatch')
            g=Gate(r,enable_diagnostic=True)
            for i,(n,rec) in enumerate(zip(times,records)):
                status=g.process(rec,n+r['simulated_delivery_delay_ns'],n);counts[status['reason']]+=1
                if i==4:g.approve(a,n+r['simulated_delivery_delay_ns'],times[4])
            require(sum(x['observation_valid'] for x in records)==oc['counts'][arm]['valid_observations'],'per arm count')
        expected=r['expected'];require(counts=={'diagnostic_pose':expected['diagnostic_poses'],'startup_withheld':expected['startup_withheld'],'matcher_rejected':expected['matcher_rejected']},'bridge policy gate')
        # Sensor-only: no historical estimated trajectory, point cloud, GNSS or truth extracted.
        (out/'records.jsonl').write_bytes(raw);(out/'local.txt').write_bytes(local)
        write(out/'startup.json',dict(receipt=a,input_end_ns=times[4],stamps_ns=times[:5]))
        result=dict(experiment_id=r['experiment_id'],input_records=413,source_local_states=len(localtrack),exact_same_state_packets=len(times),expected_status=dict(counts),prior_qualification_sha256=digest(member(c,'qualification.json')),policy=r['policy'],approval_is_simulated_lower_bound=True,hf_eligible=0,promotion=False)
        write(out/'resolved-plan.json',result);print(json.dumps(result),flush=True)
def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--archives',nargs=3,type=pathlib.Path);a=p.parse_args()
    if a.archives:prepare(a.archives,a.out);return
    r=read(REQ);paths=[];a.out.mkdir(parents=True,exist_ok=True)
    for key in ('c2_compact','c2_raw','lio_raw'):
        f=a.out/(key+'.zip');spec=r[key]
        with f.open('wb') as o:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{spec['id']}/zip"],stdout=o,check=True)
        paths.append(f)
    prepare(paths,a.out)
if __name__=='__main__':main()
