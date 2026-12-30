"""Prepare exact original D03/D04 tapes and disk prior map, identical for MAP_OFF/ON."""
import sys,shutil,json
from pathlib import Path
from e06_b2e5b_runtime import load_catalog,read,sha
from e06_b2e5d1_lio_runtime import main as full_lio
LOCKS={
'D03':('73ff243431d146c33294a1c37e1ce5810c9c80096fc6d1c1ab1c11d3497027db',{'/livox/lidar':2111,'/livox/imu':21111}),
'D04':('0a32544ad559f970951c661ffc8b50aa7314b0c50389dd3d6a534e9c39aa6a5c',{'/livox/lidar':5225,'/livox/imu':136422})}
def main(ds,catalog,consumer,rt,out):
    m,index=load_catalog(ds,catalog);full_lio(ds,catalog,rt,out);x=read(rt/'manifest.json')
    lock,counts=LOCKS[ds];assert x['tape_sha256']==lock and x['counts']==counts
    x.pop('map_access');x.pop('seed_access')
    x.update(stage='E06-B2-E5-G6',map_sha256=m['map_sha256'],seed_sha256=m['seed_sha256'])
    canonical=json.dumps(x,indent=2,sort_keys=True,allow_nan=False)+'\n'
    (rt/'manifest.json').write_text(canonical);(out/'paired-runtime-manifest.json').write_text(canonical)
    ci=read(consumer/'index.json');assert ci['dataset']==ds and sha(consumer/'index.json')==m['consumer_index_sha256'] and sha(consumer/ci['map'])==m['map_sha256']
    shutil.copyfile(consumer/ci['map'],rt/'map.pcd');shutil.copyfile(catalog/'seed.json',rt/'seed.json')
    assert sha(rt/'map.pcd')==x['map_sha256'] and sha(rt/'seed.json')==x['seed_sha256']
    assert {p.name for p in rt.iterdir()}=={'manifest.json','tape.sqlite','map.pcd','seed.json'}
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
