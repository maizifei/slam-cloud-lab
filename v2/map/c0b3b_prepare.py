"""Recover exact map/point clouds and locked B3-A receipts. Evaluator-only history."""
import argparse,json,os,zipfile
from pathlib import Path
import offline_yaw_diag as old
from native import digest,read,write,require
from map_checkpoint import gh_download
HERE=Path(__file__).resolve().parent
R=HERE/'a2c0b3b-request.json'
def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    r=read(R);a.out.mkdir(parents=True,exist_ok=True);old.prepare(a.root,a.out)
    d=a.root/'private';c=read(HERE/'a2c0a-request.json');b=read(HERE/'a2c0b2-request.json')
    require(digest(a.out/'prior-input-lock.json')==r['prior_map_input_lock_sha256'],'prior lock')
    def get(spec,name):
        path=d/(name+'.zip');gh_download(os.environ['GITHUB_REPOSITORY'],spec['id'],path,'sha256:'+spec['digest'].removeprefix('sha256:'))
        return zipfile.ZipFile(path)
    import hashlib
    sha=lambda x:hashlib.sha256(x).hexdigest()
    with get(r['b3a_compact'],'b3a-compact') as z,get(r['b3a_raw'],'b3a-raw') as raw:
        q=z.read('qualification.json');src=z.read('source-receipt.json')
        require(q==raw.read('qualification.json') and src==raw.read('source-receipt.json'),'B3-A compact/raw mismatch')
        require(sha(q)==r['b3a_qualification_sha256'] and sha(src)==r['b3a_source_receipt_sha256'],'B3-A lock')
        qq=json.loads(q);ss=json.loads(src)
        require(qq['diagnostic_pass'] and qq['ros_sensor_to_hf_end_to_end'] and qq['native_api_equivalence_screen_pass'] and not qq['promotion'],'B3-A not qualified')
        require(digest(d/'local.txt')==ss['source_imu_audit']['local_pose_sha256'],'local pose unchanged')
        (a.out/'prior-b3a-qualification.json').write_bytes(q);(d/'b3a-source.json').write_bytes(src)
    with get(c['c2_raw'],'c2') as z:
        records=z.read('evidence/v2-map-c2/observation-records.jsonl')
        seed=z.read('raw-startup/nominal/approved-seed.txt')
        approval=z.read('raw-startup/nominal/startup-approval.json')
        require(sha(records)==c['records_sha256'] and sha(seed)==c['startup_seed_sha256'],'C2 record and seed lock')
        require(json.loads(approval)['approved'] and json.loads(approval)['approved_seed_sha256']==sha(seed),'seed approval')
        (d/'prior-observations.jsonl').write_bytes(records);(d/'approved-seed.txt').write_bytes(seed);(d/'startup-approval.json').write_bytes(approval)
    with get(b['imu'],'imu') as z:
        tape=z.read('imu.csv');require(sha(tape)==b['imu_csv_sha256']==ss['source_imu_audit']['imu_tape_sha256'],'IMU tape SHA')
        (d/'imu.csv').write_bytes(tape)
    require(digest(a.root/'input/map.pcd')==c['map_sha256'],'map identity')
    write(a.out/'resolved-plan.json',dict(r,input_lock_sha256=digest(a.out/'prior-input-lock.json'),map_sha256=c['map_sha256'],seed_sha256=c['startup_seed_sha256'],local_pose_sha256=digest(d/'local.txt'),imu_tape_sha256=sha(tape),prior_records_sha256=sha(records),hf_launched=False,reference_available_to_matcher=False,gnss_enabled=False,promotion=False))
if __name__=='__main__':main()
