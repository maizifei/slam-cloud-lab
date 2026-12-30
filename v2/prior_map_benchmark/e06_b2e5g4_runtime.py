"""D04 S2 seeded baseline: exact G3 CustomMsg/IMU tape, original immutable tiles."""
import sys,shutil
from pathlib import Path
from e06_b2e5g3_runtime import main as prepare_pair
from e06_b2e5b_runtime import read,sha
def main(catalog,rt,out):
    prepare_pair('LIO',catalog,Path('/nonexistent'),rt,out)
    m=read(rt/'manifest.json')
    shutil.copyfile(catalog/'seed.json',rt/'seed.json')
    assert sha(rt/'seed.json')==m['seed_sha256']
    assert {p.name for p in rt.iterdir()}=={'tape.sqlite','manifest.json','seed.json'}
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
