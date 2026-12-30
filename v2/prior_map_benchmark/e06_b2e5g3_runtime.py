"""Reuse exact full CustomMsg/IMU tape (E5-D1); only MAP receives map and unique seed."""
import sys,shutil,json
from pathlib import Path
from e06_b2e5b_runtime import load_catalog,read,sha,write
from e06_b2e5d1_lio_runtime import main as full_lio
LOCK='0a32544ad559f970951c661ffc8b50aa7314b0c50389dd3d6a534e9c39aa6a5c'
def main(mode,catalog,consumer,rt,out):
    assert mode in ('LIO','MAP');ds='D04'
    m,index=load_catalog(ds,catalog)
    full_lio(ds,catalog,rt,out);x=read(rt/'manifest.json')
    assert x['tape_sha256']==LOCK and x['counts']=={'/livox/lidar':5225,'/livox/imu':136422}
    # Same manifest in both arms; metadata hashes do not give LIO runtime the actual seed/map.
    x.pop('map_access');x.pop('seed_access')
    x.update(stage='E06-B2-E5-G3',map_sha256=m['map_sha256'],seed_sha256=m['seed_sha256'])
    canonical=json.dumps(x,indent=2,sort_keys=True,allow_nan=False)+'\n'
    (rt/'manifest.json').write_text(canonical);(out/'paired-runtime-manifest.json').write_text(canonical)
    if mode=='MAP':
        ci=read(consumer/'index.json');assert ci['dataset']==ds and sha(consumer/'index.json')==m['consumer_index_sha256'] and sha(consumer/ci['map'])==m['map_sha256']
        shutil.copyfile(consumer/ci['map'],rt/'map.pcd');shutil.copyfile(catalog/'seed.json',rt/'seed.json')
    assert {p.name for p in rt.iterdir()}==({'manifest.json','tape.sqlite','map.pcd','seed.json'} if mode=='MAP' else {'manifest.json','tape.sqlite'})
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
