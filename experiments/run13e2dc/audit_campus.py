#!/usr/bin/env python3
"""Campus06 exact transport and real optimized covariance checks.
No use of conditional reference to select factors or alter the estimator.
"""
import hashlib,itertools,json,math,sqlite3,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'run13e2db'))
from audit_walk import stats,parse,lifecycle,get_params,digest,selftest as walk_selftest
IDS=('D00','D10','D20','D30')
COUNTS={'imu':125822,'lidar':6291,'gnss':373}
TOPICS={'imu':'/livox/imu','lidar':'/rtk/livox_lidar','gnss':'/rtk/fixed'}
LOGICAL='082ccc26cc771ab7d3c28e42d23b1ed8026b7bfca30a018ddc47126d28ec0a9c'
OLD_LIO='71693dc111e23131a54ae4945b7446af91bb36718fb5bc599a59e72e9a93796c'
RECEIPTS={'imu':'imu','lio_imu':'imu','lio_lidar':'lidar','gnss':'gnss'}

def write(out,obj):
    out.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
    print(json.dumps(obj,indent=2,allow_nan=False),flush=True)

def read(p):
    return list(map(int,p.read_text().splitlines()))

def compare(expected,actual):
    mismatch=next((dict(index=i,expected_ns=a,received_ns=b) for i,(a,b) in enumerate(itertools.zip_longest(expected,actual)) if a!=b),None)
    return dict(expected_count=len(expected),received_count=len(actual),first_mismatch=mismatch,pass_exact=mismatch is None)

def prepare(bag,out):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu,NavSatFix
    from livox_ros_driver2.msg import CustomMsg
    proof=json.loads((out/'association_input.json').read_text())
    assert proof['logical_sha256']==LOGICAL
    assert proof['counts']=={TOPICS[k]:n for k,n in COUNTS.items()}
    dbs=list(bag.glob('*.db3'));assert len(dbs)==1
    with sqlite3.connect(dbs[0].resolve().as_uri()+'?mode=ro',uri=True) as db:
        for name,typ in [('imu',Imu),('lidar',CustomMsg),('gnss',NavSatFix)]:
            stamps=[]
            for raw, in db.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? ORDER BY m.timestamp,m.id",(TOPICS[name],)):
                t=deserialize_message(raw,typ).header.stamp
                stamps.append(t.sec*1000000000+t.nanosec)
            assert len(stamps)==COUNTS[name],(name,len(stamps))
            if name=='imu':assert all(a<b for a,b in zip(stamps,stamps[1:]))
            (out/f'{name}_expected_ns.txt').write_text(''.join(f'{t}\n' for t in stamps))
            print(name,len(stamps),flush=True)

def receipts(root,out):
    expected={k:read(out/f'{k}_expected_ns.txt') for k in COUNTS}
    assert all(len(expected[k])==n for k,n in COUNTS.items())
    variants={}
    for v in IDS:
        d=root/v;r={}
        for name,kind in RECEIPTS.items():
            try:
                p=d/f'{name}_received_ns.txt'
                r[name]=compare(expected[kind],read(p))
                r[name]['sha256']=digest(p)
            except (OSError,ValueError) as e:r[name]=dict(pass_exact=False,error=str(e))
        try:
            g=json.loads((d/'startup_gate.json').read_text())
            r['startup']=dict(pass_exact=bool(g['ready'] and g['resumed'] and g['stable_seconds']>=4.))
        except (OSError,ValueError,KeyError) as e:r['startup']=dict(pass_exact=False,error=str(e))
        variants[v]=r
    result=dict(variants=variants,all_pass=all(r['pass_exact'] for v in variants.values() for r in v.values()))
    write(out/'sensor_delivery_audit.json',result)
    assert result['all_pass'],'Campus exact sensor delivery/startup failed'

def regression(d,old,now_metrics,old_metrics,now_errors,old_errors):
    p=get_params(d);q=get_params(old)
    for x in (p,q):
        x['adapter'].pop('output_dir',None);x['adapter'].pop('reference_walk_rotation_model',None)
    parameters_equal=p==q
    a=np.loadtxt(d/'lio_local.tum',ndmin=2);b=np.loadtxt(old/'lio_local.tum',ndmin=2)
    t=b[(b[:,0]>=a[0,0])&(b[:,0]<=a[-1,0]),0]
    assert len(t)>0
    e=np.column_stack([np.interp(t,a[:,0],a[:,i])-np.interp(t,b[:,0],b[:,i]) for i in (1,2,3)])
    paired=float(np.sqrt(np.mean(np.sum(e*e,axis=1))))
    # Verify exactly the historical evaluation epochs and reference E/N/U coordinates.
    g=np.loadtxt(now_errors,delimiter=',',skiprows=1,ndmin=2);h=np.loadtxt(old_errors,delimiter=',',skiprows=1,ndmin=2)
    common=bool(g.shape==h.shape and np.array_equal(g[:,0],h[:,0]) and np.allclose(g[:,4:7],h[:,4:7],rtol=0,atol=1e-7))
    delta={k:float(now_metrics['common_reference'][k]-old_metrics['common_reference'][k]) for k in ('rmse_3d','rmse_xy','rmse_z')}
    jump=float(now_metrics['global_jump']['max_m']-old_metrics['global_jump']['max_m'])
    old_edges,_,_=parse(old/'hf.log');new_edges,_,_=parse(d/'hf.log')
    pairs={k[1:] for k in old_edges}=={k[1:] for k in new_edges}
    life=lifecycle(d)==lifecycle(old)
    assert digest(old/'lio_local.tum')==OLD_LIO,'unexpected historical LIO'
    result=dict(parameters_equal=parameters_equal,exact_historical_lio=digest(d/'lio_local.tum')==OLD_LIO,
        paired_lio_rmse_m=paired,historical_lio_coverage=len(t)/len(b),same_reference_epochs_and_xyz=common,
        conditional_rmse_delta_m=delta,antenna_max_step_delta_m=jump,lifecycle_equal=life,
        old_edges=len(old_edges),current_edges=len(new_edges),same_reference_key_pairs=pairs)
    result['pass']=bool(parameters_equal and len(t)>=.98*len(b) and paired<=.02 and common and
        max(map(abs,delta.values()))<=.02 and abs(jump)<=.05 and pairs and life and len(old_edges)==len(new_edges)==35)
    return result

def walk(root,out,past):
    m=json.loads((out/'paired_metrics.json').read_text());n=json.loads((past/'run13e2c/paired_metrics.json').read_text())
    assert m['reference_supported'] and m['all_integrity_pass']
    assert m['common_ref_n']==n['common_ref_n']==582 and m['common_fixed_n']==n['common_fixed_n']==326
    variants={}
    for v in IDS:
        try:
            r=stats(root/v)
            if v in ('D00','D10'):
                c={'D00':'C00','D10':'C10'}[v]
                r['historical_regression']=regression(root/v,past/'run13b'/c,m['variants'][v],n['variants'][c],
                    out/f'{v}_common_errors.csv',past/'run13e2c'/f'{c}_common_errors.csv')
            r['pass']=r.get('historical_regression',{}).get('pass',True)
        except (AssertionError,ValueError,OSError,KeyError,TypeError,np.linalg.LinAlgError) as e:r=dict(error=str(e),pass_=False,**{'pass':False})
        variants[v]=r
    hashes={v:digest(root/v/'lio_local.tum') if (root/v/'lio_local.tum').is_file() else None for v in IDS}
    exact=bool(all(hashes.values()) and len(set(hashes.values()))==1)
    result=dict(variants=variants,lio_sha256=hashes,exact_paired_lio=exact,historical_lio_sha256=OLD_LIO,
      all_pass=bool(exact and all(r['pass'] for r in variants.values())),
      limitation='Same conditional ENU antenna reference, not independent certified truth.')
    (out/'gravity_walk_audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({**result,'variants':{v:{k:x for k,x in r.items() if k!='edges'} for v,r in variants.items()}},indent=2,allow_nan=False))
    assert result['all_pass'],'Campus covariance / historical regression / LIO audit failed'

def selftest():
    walk_selftest()
    assert compare([1,2,3],[1,2,3])['pass_exact']
    for a in ([2,3],[1,3],[1,2],[1,2,2,3],[1,3,2]):
        assert not compare([1,2,3],a)['pass_exact']
    print('Campus receipt audit selftest PASS')

if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='prepare':prepare(Path(sys.argv[2]),Path(sys.argv[3]))
    elif mode=='receipts':receipts(Path(sys.argv[2]),Path(sys.argv[3]))
    elif mode=='walk':walk(Path(sys.argv[2]),Path(sys.argv[3]),Path(sys.argv[4]))
    elif mode=='selftest':selftest()
    else:raise ValueError(mode)
