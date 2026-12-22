"""Lock successful D DDS experiment and recover evaluator-only same-source baseline."""
import argparse,pathlib,os,subprocess,json
from c0a_prepare import read,write,member,archive,digest
from map_bridge_gate import require
HERE=pathlib.Path(__file__).resolve().parent
REQ=HERE/'a2c0b3live-request.json'
def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=pathlib.Path,required=True);p.add_argument('--prior',type=pathlib.Path,required=True);p.add_argument('--archives',type=pathlib.Path);a=p.parse_args()
    r=read(REQ);a.prior.mkdir(parents=True,exist_ok=True)
    def get(k):
        s=r[k]
        if a.archives:return a.archives/(str(s['id'])+'.zip')
        f=a.prior/(k+'.zip')
        with f.open('wb') as out:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{s['id']}/zip"],stdout=out,check=True)
        return f
    with archive(r['prior_compact'],get('prior_compact')) as c,archive(r['prior_raw'],get('prior_raw')) as z:
        require(all(member(c,n)==member(z,n) for n in c.namelist()),'D compact/raw')
        q=member(c,'qualification.json');s=member(c,'source-receipt.json');require(digest(q)==r['prior_qualification_sha256'],'D qualification lock')
        nq=json.loads(q);ss=json.loads(s)
        require(nq['diagnostic_pass'] and nq['actual_ros_consumer'] and nq['historical_state_association_pass'] and nq['transport_negative_gate_pass'] and not nq['promotion'],'D gate')
        require(digest((a.fixture/'source-receipt.json').read_bytes())==ss['source_receipt_sha256'],'identical B2 source fixture')
        (a.prior/'qualification.json').write_bytes(q)
        (a.prior/'source-receipt.json').write_bytes(s)
        (a.prior/'map_off-local.csv').write_bytes(member(z,'map_off/propagated.csv'))
    loc=(a.fixture/'local.txt').read_bytes();imu=(a.fixture/'imu.txt').read_bytes()
    receipt=dict(experiment_id=r['experiment_id'],prior_d_qualification_sha256=digest(q),prior_d_source_sha256=digest(s),sensor_source_sha256=ss['source_receipt_sha256'],local_sha256=digest(loc),imu_sha256=digest(imu),origin_ns=ss['origin_ns'],bootstrap_ns=ss['bootstrap_ns'],bootstrap_source_ns=ss['bootstrap_source_ns'],local_count=len(loc.splitlines()),imu_count=len(imu.splitlines()),live_startup_time_not_preassigned=True,live_tracking_receipt_not_replayed=True,gnss_enabled=False,promotion=False)
    require(receipt['local_count']==581 and receipt['imu_count']==12017,'sensor coverage')
    write(a.fixture/'live-receipt.json',receipt);print(json.dumps(receipt),flush=True)
if __name__=='__main__':main()
