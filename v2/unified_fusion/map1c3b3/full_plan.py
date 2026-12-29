"""Deterministic full replay plan from exact C3-A and B3-M-R1 source tapes.
No query truth, no synthetic tail, no output-driven selection.
"""
import collections as C,math,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map1c3b2'))
import plan as p
IMU,LIO,GNSS,MAP,ANCHOR=p.IMU,p.LIO,p.GNSS,p.MAP,p.ANCHOR
ARMS=('H','G-native','M050','G-anchor','J050')
TOPICS={
    'H':(IMU,LIO),
    'G-native':(IMU,LIO,GNSS),
    'M050':(IMU,LIO,ANCHOR,MAP),
    'G-anchor':(IMU,LIO,ANCHOR,GNSS),
    'J050':(IMU,LIO,ANCHOR,MAP,GNSS),
}
def xyz_dist(a,b):return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))
def compute(fixed,shared):
    # Independently reproduce previously CI-qualified B2 prefix as an invariant.
    prefix,*_=p.compute(fixed,shared)
    assert prefix==p.read(H.parent/'map1c3b2/LOCAL_PLAN.json')
    raw=list(p.rows(shared/'bag'));q=p.fingerprint(raw);boot=p.read(shared/'m_source_verified.json');gs=p.read(fixed/'gnss.json')['rows'];ms=p.read(fixed/'map-replay.json')['maps']
    imu=q[IMU]['header_ns'];lio=q[LIO]['header_ns'];ts=[int(z['source_ns']) for z in gs];td=[int(z['delivery_ns']) for z in gs]
    mt=[int(z['source_ns']) for z in ms];md=[int(z['delivery_ns']) for z in ms]
    assert len(imu)==119819 and len(lio)==5867 and len(ts)==1124 and len(mt)==547
    assert all(a<b for x in (imu,lio,ts,td,mt,md) for a,b in zip(x,x[1:]))
    assert all(0<=d-t<=.5e9 for t,d in zip(ts,td)) and all(0<=d-t<=.5e9 for t,d in zip(mt,md))
    assert set(td).issubset(set(imu)) and set(md).issubset(set(imu))
    assert max(td)<=imu[-1] and ts[-1]+80_000_000>imu[-1] and ts[-2]+80_000_000<imu[-1]
    assert lio[-1]+80_000_000<=imu[-1] and mt[-1]+80_000_000<=imu[-1]
    # Match the B1 native and joint recovery criteria, with no floating-point boundary ambiguities.
    wait=[];admitted=[];runs=[];streak=0
    for i,z in enumerate(gs):
        cont=False
        if i:
            gap=ts[i]-ts[i-1];step=xyz_dist(z['position_m'],gs[i-1]['position_m'])
            assert abs(step-2.)>1e-6 and abs(gap-250_000_000)>1000
            cont=gap<=250_000_000 and step<2.
        if not cont:
            streak=0
            runs.append(dict(index=i,source_ns=ts[i],previous_source_ns=ts[i-1] if i else None,
                gap_s=(ts[i]-ts[i-1])/1e9 if i else None,step_m=xyz_dist(z['position_m'],gs[i-1]['position_m']) if i else None))
        streak+=1
        (wait if streak<3 else admitted).append(ts[i])
    assert len(wait)==6 and len(admitted)==1118 and admitted[-1]==ts[-1]
    gap=max(runs[1:],key=lambda x:x['gap_s']);assert gap['gap_s']==461.4
    plan=dict(stage='Map-1-C3-B3',source_receipt_sha256=p.sha(shared/'shared_receipt.json'),first_imu_ns=imu[0],end_imu_ns=imu[-1],
        full_duration_s=(imu[-1]-imu[0])/1e9,lio_last_age_ms=(imu[-1]-lio[-1])/1e6,terminal_fix_ns=ts[-1],
        terminal_fix_age_ms=(imu[-1]-ts[-1])/1e6,clean_gnss_count=len(ts),clean_map_count=len(mt),
        imu_lio_fingerprints=p.compact(q),bootstrap_ns=boot['bootstrap_source_ns'],approval_ns=boot['registration_delivery_ns'],
        recovery_wait_ns=wait,expected_admitted_count=len(admitted),eligible_after_real_tail_count=len(admitted)-1,
        recoveries=runs,largest_fixed_gap=gap,map_observations_inside_largest_gap=sum(gap['previous_source_ns']<x<gap['source_ns'] for x in mt),
        covariance_qualified=False,query_truth_read=False,promotion=False)
    return plan,raw,gs,ms,boot,admitted
if __name__=='__main__':
    P,*_=compute(*map(Path,sys.argv[1:3]));p.write(Path(sys.argv[3]),P);print(Path(sys.argv[3]).read_text())
