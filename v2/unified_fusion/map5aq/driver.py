"""Load AK entrypoint under unique name; never shadow historical module replay."""
import runpy,sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5ak'))
ak=runpy.run_path(str(U/'map5ak/replay.py'),run_name='_map5ak_entrypoint')
# The nested history explicitly imports a DIFFERENT module named replay.
assert ak['old'].full is not None and ak['p'].fingerprint and ak['a'].factor
