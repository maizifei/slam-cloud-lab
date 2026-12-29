"""Pure offline deterministic B2 smoke plan. Never consume query truth."""
import bisect, collections, hashlib, json, sqlite3, struct, sys
from pathlib import Path
H=Path(__file__).resolve().parent
IMU='/livox/imu';LIO='/lio/odom';GNSS='/rtk/fixed';MAP='/map/prior_pose';ANCHOR='/map/prior_anchor'
ARMS=('J-clean','G-anchor','J-probe')
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,v):p.write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
def epoch(b):
    s,n=struct.unpack_from('<iI',b,4)
    assert b[:4]==b'\0\1\0\0' and n<10**9
    return s*10**9+n
def rows(p):
    db,=p.glob('*.db3')
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        yield from c.execute('SELECT t.name,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id ORDER BY m.timestamp,m.id')
def fingerprint(rs):
    h={};ts=collections.defaultdict(list)
    for n,r,b in rs:
        h.setdefault(n,hashlib.sha256()).update(struct.pack('>QQ',r,len(b))+b);ts[n].append(epoch(b))
    return {n:dict(count=len(ts[n]),sha256=v.hexdigest(),header_ns=ts[n]) for n,v in h.items()}
def compact(q):return {k:{n:v for n,v in x.items() if n!='header_ns'} for k,x in q.items()}
def compute(fixed,shared):
    f=read(fixed/'fixture-manifest.json');assert not f['query_truth_read'] and f['map_count']==547 and f['gnss_count']==1124
    for n,h in f['files'].items():assert sha(fixed/n)==h,n
    assert sha(fixed/'gnss.json')=='b4e0d352efdb0758ec68e91e022898cd0520ded2d2be96ac6e99d22013ae72a9'
    assert sha(fixed/'georef.json')=='692019aeb870a8aed4372943174fa3f378df0867d2ce796fb0e893d64cd27056'
    receipt=read(shared/'shared_receipt.json')
    actual={p.relative_to(shared).as_posix():sha(p) for p in shared.rglob('*') if p.is_file() and p.name!='shared_receipt.json'}
    assert actual==receipt['files']
    assert sha(shared/'shared_receipt.json')=='84e9c705b76f56d9ac957478860e2751c586ed2d8217a4d1d42a2e1535979210'
    assert receipt['semantic']['all_decoded_ros_fields_exact'] and receipt['semantic']['source_and_delivery_stamps_exact']
    original=list(rows(shared/'bag'));q=fingerprint(original);assert q==read(shared/'input.json') and compact(q)==receipt['fingerprints']
    imu=[r for n,r,d in original if n==IMU];assert len(imu)==119819
    boot=read(shared/'m_source_verified.json');approval=boot['registration_delivery_ns'];t0=boot['bootstrap_source_ns']
    assert boot==read(H.parent/'map1c2b/M_SOURCE_PREFLIGHT.json')
    gnss=read(fixed/'gnss.json');assert gnss['sigma_m']==[.2,.2,.3] and not gnss['covariance_qualified']
    g=gnss['rows'];m=read(fixed/'map-replay.json')['maps']
    assert len(g)==1124 and len(m)==547
    assert all(x['status']==4 and x['frame']=='enu_ellipsoid' for x in g)
    # First prefix terminating at actual GNSS delivery after >=400 fixes with
    # full inherited LIO scheduling tail; GNSS terminal fix cannot reach 80 ms.
    for k in range(400,450):
        end=int(g[k]['delivery_ns']);last_lio=max(epoch(d) for n,r,d in original if n==LIO and r<=end)
        if end-last_lio>=100_000_000 and 50_000_000<=end-int(g[k]['source_ns'])<70_000_000:break
    else:raise AssertionError('no predeclared valid prefix')
    assert end in imu
    prefix=[x for x in original if x[1]<=end]
    ms=[x for x in m if int(x['delivery_ns'])<=end];gs=g[:k+1]
    assert len(ms)>=30 and len(gs)>=400 and int(gs[-1]['source_ns'])+80_000_000>end
    def tick(t):
        i=bisect.bisect_left(imu,t);assert i<len(imu);return imu[i]
    delayed=tick(approval+400_000_000)
    duplicate_anchor=tick(approval+450_000_000)
    assert int(gs[2]['delivery_ns'])<delayed<duplicate_anchor<approval+480_000_000<int(ms[0]['delivery_ns'])
    probes=[]
    for kind,i,base in [('gnss_duplicate',12,12),('gnss_bad_frame',14,14),('gnss_bad_status',16,16),('gnss_bad_covariance',18,18),('gnss_stale',13,22)]:
        d=tick(int(gs[base]['delivery_ns'])+20_000_000)
        assert d<int(gs[base+1]['delivery_ns'])
        probes.append(dict(kind=kind,index=i,source_ns=int(gs[i]['source_ns']),delivery_ns=d))
    j=5;d=tick(int(ms[j]['delivery_ns'])+30_000_000);assert d<int(ms[j+1]['delivery_ns'])
    probes.append(dict(kind='map_duplicate',index=j,source_ns=int(ms[j]['source_ns']),delivery_ns=d))
    probes.append(dict(kind='anchor_duplicate',source_ns=t0,delivery_ns=duplicate_anchor))
    assert len({x['delivery_ns'] for x in probes})==len(probes)
    out=dict(stage='Map-1-C3-B2',source_receipt_sha256=sha(shared/'shared_receipt.json'),first_imu_ns=imu[0],end_imu_ns=end,
        prefix_duration_s=(end-imu[0])/1e9,lio_last_age_ms=(end-last_lio)/1e6,terminal_fix_ns=int(gs[-1]['source_ns']),
        terminal_fix_age_ms=(end-int(gs[-1]['source_ns']))/1e6,clean_gnss_count=len(gs),clean_map_count=len(ms),
        imu_lio_fingerprints=compact(fingerprint(prefix)),bootstrap_ns=t0,approval_ns=approval,delayed_anchor_delivery_ns=delayed,
        delayed_anchor_ms=(delayed-approval)/1e6,probes=probes,covariance_qualified=False,query_truth_read=False,promotion=False)
    return out,prefix,gs,ms,boot
if __name__=='__main__':
    a,*_=compute(*map(Path,sys.argv[1:3]));write(Path(sys.argv[3]),a);print(json.dumps(a,indent=2))
