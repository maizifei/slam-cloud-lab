"""Last two directional GNSS weighting controls. No systematic sweep or new fit."""
import sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5za'));import fpv_cal_replay as old
p=old.p
def prepare(case,src,g,uc,un,out):
    assert case in ('native-xy-floor5','clock-lever-xy-floor5')
    base='xy-floor1' if case=='native-xy-floor5' else 'clock-lever-xy-floor1'
    old.prep(base,src,g,uc,un,out)
    old.previous.change(out,{'min_sigma':[5.,5.,.06]})
    q=p.read(out/'source-plan.json');q.update(case=case,config_delta=dict(q['config_delta'],min_sigma=[5.,5.,.06]),diagnostic_weak_horizontal_not_vertical_only=True,formal_accuracy=False,promotion=False);p.write(out/'source-plan.json',q)
if __name__=='__main__':
    mode,*z=sys.argv[1:]
    if mode=='replay':old.old.replay(Path(z[0]))
    elif mode=='prepare':prepare(z[0],*map(Path,z[1:]))
    else:old.check(z[0],*map(Path,z[1:]))
