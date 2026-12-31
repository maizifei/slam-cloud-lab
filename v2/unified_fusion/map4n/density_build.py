"""Validate named CLI arguments before the source-only Map-4M density build."""
import argparse,sys
from pathlib import Path
U=Path(__file__).resolve().parent.parent
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--private',type=Path,required=True)
    p.add_argument('--baseline',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--preflight-only',action='store_true')
    a=p.parse_args()
    assert (a.baseline/'map.pcd').is_file() and (a.baseline/'map-report.json').is_file()
    assert not a.private.exists() and not a.out.exists()
    if a.preflight_only:
        print('density CLI and baseline preflight passed');return
    sys.path.insert(0,str(U/'map4m'))
    from dense_assets import main as build
    build(a.private,a.baseline,a.out)
if __name__=='__main__':main()
