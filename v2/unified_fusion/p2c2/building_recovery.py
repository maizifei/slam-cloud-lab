"""Building00's historical P1/P2 CAS route, not a C3-D2 case."""
import json,hashlib,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
CONTROL=HERE.parents[1]
sys.path.insert(0,str(CONTROL/'runner'))
import i2nav
from native import case,verify,check_input,read,write,require,digest

def lock_payload():
    p=Path('dataset-work/bundle')
    plan=i2nav.resolve(read(CONTROL/'runner/i2nav-retry.json'))
    lock=plan['historical_payload']
    for k,v in lock.items():
        if k!='conversion.json':require(digest(p/k)==v,'Building00 historical payload mismatch: '+k)
    c=p/'conversion.json';old=HERE/'building00-conversion.json'
    require(digest(old)==lock['conversion.json'],'frozen conversion metadata mismatch')
    new=read(c);prior=read(old)
    require({k:v for k,v in new.items() if k!='elapsed_s'}=={k:v for k,v in prior.items() if k!='elapsed_s'},'cold conversion semantic mismatch')
    write(Path('evidence/i2nav-b2/cold-conversion.json'),new)
    c.write_bytes(old.read_bytes())
    m=p/'bundle-manifest.json';q=read(m);q['files']['conversion.json']=digest(c)
    m.write_text(json.dumps(q,indent=2,sort_keys=True)+'\n')
    require(digest(c)==lock['conversion.json'],'restored metadata mismatch')
    print('BUILDING00 historical payload verified (only elapsed_s replaced)',flush=True)

def score():
    root=Path.cwd();n=root/'evidence/i2nav-b2'
    plan=i2nav.resolve(read(CONTROL/'runner/i2nav-retry.json'));spec=case('i2nav-robot','building00')
    key=plan['contract_key'];store=root/'runner-store'/key;view=root/'runner-input'
    m=verify(spec,store);i2nav.check_identity(plan,m);check_input(view)
    cache=read(n/'cache-receipt.json')
    require(cache['verified_payload'] and cache['historical_payload_equal'] and cache['reference_excluded'] and digest(store/'bundle-manifest.json')==cache['manifest_sha256'],'historical CAS receipt')
    audit=read(root/'evidence/p2c2-audit.json');a=audit['association']
    require(audit['checks']['actual_strict_association'] and audit['checks']['runtime_and_native_evaluator'] and a['association_pass'],'strict native gate')
    write(n/'association_audit.json',a)
    summary=read(n/'adapter_summary.json')
    write(n/'execution-receipt.json',dict(replay_pass=True,evaluation_pass=True,association_pass=True,heading_locked=summary['heading_locked'],contract_key=key,sequence='building00',exact_callbacks=audit['checks']['all_callbacks_exact'],promotion=False))
    sys.path.insert(0,str(CONTROL/'benchmark_pair/c2'))
    import paired
    require(paired.REQ['cases']['i2nav-robot']['reference_sha256']==plan['historical_payload']['reference/truth_mid360_enu_flu.tum'],'paired reference lock')
    out=root/'evidence/c2/building00';out.mkdir(parents=True)
    q=paired.i2nav(root,out)
    q.update(dataset='i2nav-robot',sequence='building00',status='native_paired_evaluated',native_rerun=True,promotion=False,algorithm_tuning=False)
    write(out/'result.json',q)

if __name__=='__main__':
    {'lock':lock_payload,'score':score}[sys.argv[1]]()
