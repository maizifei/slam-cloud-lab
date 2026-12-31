"""Evaluate actual receiver measurement availability only, before any replay."""
import sys,collections
from pathlib import Path
import numpy as np
from contracts import read,write
from geom_assets import sha
from georef import sidecar
def main(seq,path,q,out):
    s=read(q/'source-lock.json');assert s['sequence']==seq and sha(path)==s['sidecar_sha256']
    t,v=sidecar(path);assert len(t)==s['sidecar_rows'];f=np.flatnonzero(v[:,3]==4)
    groups=np.split(f,np.flatnonzero((np.diff(f)>1)|(np.diff(t[f])>300_000_000))+1) if len(f) else []
    data=[dict(count=len(g),duration_s=float((t[g[-1]]-t[g[0]])/1e9),start_from_record_begin_s=float((t[g[0]]-t[0])/1e9)) for g in groups]
    out.mkdir(parents=True,exist_ok=True)
    write(out/'report.json',dict(stage='Map-4S-Stadtgarten-GNSS-availability',sequence=seq,sidecar_sha256=sha(path),observations=len(t),fixed=len(f),status_counts=dict(collections.Counter(str(int(x)) for x in v[:,3])),fixed_runs=data,max_fixed_gap_s=float(np.max(np.diff(t[f]))/1e9) if len(f)>1 else None,metadata_not_factor_admission=True,quality_covariance_unqualified=True,promotion=False))
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
