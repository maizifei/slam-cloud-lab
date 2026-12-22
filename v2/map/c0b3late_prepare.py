"""Validate actual startup receipt, recover only historical sensor fixture and two-arm late map input."""
import argparse,json,os,pathlib,subprocess,zipfile
from c0a_prepare import read,write,archive,member,digest
from map_bridge_gate import require
HERE=pathlib.Path(__file__).resolve().parent
def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=pathlib.Path,required=True);p.add_argument('--prior',type=pathlib.Path,required=True);p.add_argument('--archives',type=pathlib.Path);a=p.parse_args()
    r=read(HERE/'a2c0b3late-request.json');a.prior.mkdir(parents=True,exist_ok=True)
    def get(k):
        spec=r[k]
        if a.archives:return a.archives/(str(spec['id'])+'.zip')
        path=a.prior/(k+'.zip')
        with path.open('wb') as f:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{spec['id']}/zip"],stdout=f,check=True)
        return path
    with archive(r['startup_compact'],get('startup_compact')) as c,archive(r['startup_raw'],get('startup_raw')) as z:
        q=member(c,'qualification.json');require(q==member(z,'qualification.json') and digest(q)==r['startup_qualification_sha256'],'startup qualification lock')
        x=json.loads(q);require(x['search_approval_pass'] and not x['live_static_init_eligible'] and x['diagnostic_complete'] and not x['promotion'],'actual moving startup gate')
        require(x['approval_source_time_lower_bound_ns']==r['approval_source_lower_bound_ns'],'approval source time lock')
        (a.prior/'startup-qualification.json').write_bytes(q)
    with archive(r['b2_map_off_raw'],get('b2_map_off_raw')) as z:
        q=member(z,'qualification.json');require(digest(q)==r['b2_qualification_sha256'] and json.loads(q)['diagnostic_pass'],'B2 baseline lock')
        source=member(z,'source-receipt.json');require(source==(a.fixture/'source-receipt.json').read_bytes(),'same original B2 fixture')
        for f in ('propagated.csv','optimized.csv'):(a.prior/('b2-'+f)).write_bytes(member(z,'map_off/'+f))
    source=read(a.fixture/'source-receipt.json');startup=read(a.fixture/'startup.json')
    require(x['seed_sha256']==startup['receipt']['approved_seed_sha256'],'same seed')
    origin,boot,source_n=map(int,(a.fixture/'seed.txt').read_text().splitlines()[0].split())
    lines=(a.fixture/'seed.txt').read_text().splitlines()
    require(str(source_n)==source['approval_source_ns'] and boot==source_n+50000000 and x['startup_stamps_ns'][-1]==str(source_n),'same static reference')
    approved=int(r['approval_source_lower_bound_ns'])
    require(approved>boot and source['static_checks']['displacement_m']<.1,'separate local/startup phase')
    (a.fixture/'local-bootstrap.txt').write_text(f'{origin} {boot} {source_n}\n'+lines[3]+'\n')
    (a.fixture/'late-map-seed.txt').write_text(f'{approved}\n'+lines[1]+'\n'+lines[2]+'\n')
    rows=[line for line in (a.fixture/'clean.txt').read_text().splitlines() if int(line.split()[0])>approved]
    require(len(rows)==r['expected_post_approval_clean'],'post-approval map count')
    (a.fixture/'late-clean.txt').write_text('\n'.join(rows)+'\n')
    (a.fixture/'late-map_off.txt').write_text('')
    receipt=dict(experiment_id=r['experiment_id'],actual_startup_qualification_sha256=r['startup_qualification_sha256'],first_map_approval_source_lower_bound_ns=str(approved),independent_static_local_bootstrap_ns=str(boot),local_seed_reference_ns=str(source_n),origin_ns=str(origin),map_candidates_after_approval=len(rows),map_candidate_delivery_is_simulated=True,bootstrap_uses_map_seed=False,world_gauge='hf_world_local_gravity',map_registration='immutable T_map_hf established at late approval; inverse-transform accepted observations',source_receipt=source,gnss_enabled=False,promotion=False)
    write(a.fixture/'late-receipt.json',receipt);print(json.dumps(receipt),flush=True)
if __name__=='__main__':main()
