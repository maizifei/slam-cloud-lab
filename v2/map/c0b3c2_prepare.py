"""Direct immutable full-source reader; physically separate runtime and evaluator inputs."""
import argparse,bisect,csv,hashlib,io,json,math,os,pathlib,shutil,subprocess,zipfile
HERE=pathlib.Path(__file__).resolve().parent
def sha(b):return hashlib.sha256(b).hexdigest()
def require(ok,msg):
    if not ok:raise ValueError(msg)
def write(p,o):p.write_text(json.dumps(o,indent=2,allow_nan=False)+'\n')
def get(spec,cache):
    p=cache/(str(spec['id'])+'.zip')
    if not p.exists():
        with p.open('wb') as f:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{spec['id']}/zip"],stdout=f,check=True)
    require(sha(p.read_bytes())==spec['sha256'],'archive digest '+str(spec['id']))
    return p
def prepare(a):
    r=json.loads((HERE/'a2c0b3c2-request.json').read_text());a.out.mkdir(parents=True,exist_ok=True);a.cache.mkdir(parents=True,exist_ok=True,mode=0o700);a.cache.chmod(0o700)
    with zipfile.ZipFile(get(r['source'],a.cache)) as z:
        m=z.read('source-manifest.json');s=json.loads(m);require(m==(HERE/'c0b3c1-r2-result.json').read_bytes() and sha(m)==r['source_manifest_sha256'] and s['source_qualification_pass'],'source manifest identity')
        expected={'source-manifest.json','local.txt','imu.csv','dense/packets.txt',*('dense/'+k for k in s['cloud_sha256'])}
        require(len(z.namelist())==len(expected)==591 and set(z.namelist())==expected,'archive member identity')
        local=z.read('local.txt');imu=z.read('imu.csv');pack=z.read('dense/packets.txt')
        for b,k in ((local,'local_pose_sha256'),(imu,'imu_csv_sha256'),(pack,'packet_manifest_sha256')):require(sha(b)==s[k],'member hash '+k)
        lrows=[l.split() for l in local.decode().splitlines()];t=[int(l[0]) for l in lrows]
        rows=list(csv.DictReader(io.StringIO(imu.decode())));it=[int(x['header_ns']) for x in rows]
        require(len(it)==s['imu_count']==119819 and len(t)==s['local_count']==5867 and all(x<y for x,y in zip(t,t[1:])) and all(x<y for x,y in zip(it,it[1:])),'sensor count/order')
        keys=('ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps')
        require(all(math.isfinite(float(x[k])) for x in rows for k in keys),'IMU finite')
        converted=''.join(' '.join([x['header_ns'],*(x[k] for k in keys)])+'\n' for x in rows)
        p=pack.decode().splitlines(keepends=True);pr=[x.split() for x in p];lookup={x[0]:x[1:] for x in lrows}
        require(len(pr)==s['dense_count']==587 and [x[0] for x in pr]==sorted(s['cloud_sha256']) and all(x[1] in lookup and lookup[x[1]]==x[2:] for x in pr),'atomic PCD poses')
        gap=max(y-x for x,y in zip(it,it[1:]));delay=r['local_delivery_ns'];ref=int(pr[4][1]);boot=ref+delay
        require(gap==s['imu']['imu_max_gap_ns']==12935168 and it[-1]>=t[-1]+delay,'full duration and maximum actual IMU gap')
        dispatch=[(n,it[bisect.bisect_left(it,n+delay)]) for n in t];require(all(delay<=v-n<=delay+gap for n,v in dispatch),'first actual eligible IMU tick')
        old_bad=sum(v-n>61000000 for n,v in dispatch);native=[(n,v) for n,v in dispatch if n>boot]
        require(old_bad==6 and len(native)==5826 and it[bisect.bisect_left(it,boot)]-boot==51576,'full timeline preflight')
        a.fixture.mkdir(parents=True,mode=0o700);a.fixture.chmod(0o700)
        (a.fixture/'local.txt').write_bytes(local);(a.fixture/'imu.txt').write_text(converted)
        a.root.mkdir(parents=True,mode=0o755);a.root.chmod(0o755);(a.root/'private').mkdir(mode=0o700);pub=a.root/'input';pub.mkdir(mode=0o755);dense=pub/'packets';dense.mkdir(mode=0o700)
        (dense/'packets.txt').write_bytes(pack)
        for name,h in s['cloud_sha256'].items():
            b=z.read('dense/'+name);require(sha(b)==h,'cloud hash '+name)
            if a.arm=='clean':(dense/name).write_bytes(b)
        receipt=dict(source_artifact=r['source'],source_manifest_sha256=sha(m),local_count=len(t),imu_count=len(it),dense_count=len(pr),origin_ns=str(it[0]),bootstrap_source_ns=str(ref),bootstrap_ns=str(boot),max_imu_tick_ns=gap,max_lio_delivery_ns=delay+gap,actual_max_lio_delivery_ns=max(v-n for n,v in dispatch),old_gate_rejections=old_bad,expected_native_lio_count=len(native),local_sha256=sha(local),imu_raw_sha256=sha(imu),imu_dispatch_sha256=sha(converted.encode()),packet_manifest_sha256=sha(pack),expected_dispatch_sha256=sha(''.join(f'{n},{v}\n' for n,v in native).encode()),gnss_enabled=False,query_reference_read=False,promotion=False)
        write(a.fixture/'live-receipt.json',receipt);write(a.out/'live-source-receipt.json',receipt)
        write(a.out/'dense-packet-source.json',dict(cloud_sha256=s['cloud_sha256'],packet_manifest_sha256=sha(pack)))
    if a.arm=='clean':
        with zipfile.ZipFile(get(r['map'],a.cache)) as z:
            m=z.read('map_manifest.json');man=json.loads(m);b=z.read('map.pcd');require(sha(b)==man['map_sha256']==r['map_sha256'] and man['source_sequence']=='construction_seq1' and not man['uses_query_data'] and not man['uses_gnss_in_mapping'],'independent prior map')
            (pub/'map.pcd').write_bytes(b);(a.out/'map_manifest.json').write_bytes(m)
        with zipfile.ZipFile(get(r['prior'],a.cache)) as z:
            b=z.read('evidence/v2-map-split-a2a/seed.txt');require(sha(b)==r['prior_seed_sha256'],'original broad-search prior');(pub/'prior.txt').write_bytes(b)
        startup=pub/'startup';startup.mkdir();(startup/'packets.txt').write_text(''.join(p[:5]))
        for row in pr[:5]:shutil.copyfile(dense/row[0],startup/row[0])
        require(sha((startup/'packets.txt').read_bytes())==r['startup_packet_manifest_sha256'],'exact original startup packets')
    print(json.dumps(receipt),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for v in ('root','fixture','out','cache'):p.add_argument('--'+v,type=pathlib.Path,required=True)
    p.add_argument('--arm',choices=['clean','map_off'],required=True);prepare(p.parse_args())
