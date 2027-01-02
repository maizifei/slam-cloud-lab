"""One predeclared horizontal covariance floor control, same exact sensor tape."""
import sys,json
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5ak'));import replay as ak
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
def prep(seq,source,raw,out):
 name='map5AK-FPV2-'+seq+'-G-raw';l=R.read(H/'INPUT_LOCK.json')[name];R.meta(l);R.tree(l,raw)
 ak.prep('FPV2',seq,'G-raw',source,out)
 assert R.read(out/'input.json')==R.read(raw/'arm/input.json')
 assert R.sha(out/'core.yaml')==R.sha(raw/'arm/core.yaml')
 f=out/'adapter.yaml';q=yaml.safe_load(f.read_text());p=q['/rtk_hf_estimator']['ros__parameters']['adapter']
 assert p['min_sigma']==[.03,.03,.06]
 old=yaml.safe_load((raw/'arm/adapter.yaml').read_text());oldp=old['/rtk_hf_estimator']['ros__parameters']['adapter'];oldp['output_dir']=p['output_dir'];assert old==q
 p['min_sigma']=[1.5,1.5,.06];f.write_text(yaml.safe_dump(q))
 z=R.read(out/'source-plan.json');z.update(candidate='G-floor15',matched_raw_input=True,profile_delta={'min_sigma':[1.5,1.5,.06]},adapter_before_replay_sha256=R.sha(f),reference_free_fixed_single_delta=True);R.write(out/'source-plan.json',z)
if __name__=='__main__':prep(sys.argv[1],*map(Path,sys.argv[2:]))
