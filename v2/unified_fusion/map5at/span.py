"""One predeclared init excursion control on Parking00 and cap10 Transition01."""
import sys
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(H));import static_probe as st
sys.path.insert(0,str(U/'map5aq'));from driver import ak
import cap
p=ak['p'];R=st.R
def prep(seq,source,raw,control,out):
 if seq=='ugv_transition01':
  st.lock('map5AS-FPV2-ugv_transition01-G-cap10',control);cap.prep(source,raw,out);candidate='G-cap10-span20'
 else:
  assert seq=='ugv_parking00';st.lock('map5AK-FPV2-'+seq+'-G-raw',control);ak['prep']('FPV2',seq,'G-raw',source,out);candidate='G-span20'
 assert p.read(out/'input.json')==p.read(control/'arm/input.json') and R.sha(out/'core.yaml')==R.sha(control/'arm/core.yaml')
 f=out/'adapter.yaml';cfg=yaml.safe_load(f.read_text());prm=cfg['/rtk_hf_estimator']['ros__parameters']['adapter'];assert prm['min_span']==5.
 old=yaml.safe_load((control/'arm/adapter.yaml').read_text());old['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=prm['output_dir'];assert old==cfg
 prm['min_span']=20.;f.write_text(yaml.safe_dump(cfg))
 sp=p.read(out/'source-plan.json');sp.update(candidate=candidate,profile_delta={'min_span':20.},adapter_before_replay_sha256=R.sha(f),same_exact_covariance_and_retained_input=True);p.write(out/'source-plan.json',sp)
if __name__=='__main__':prep(sys.argv[1],*map(Path,sys.argv[2:]))
