"""Keep the archived CDR and actual factor audit, changing only a diagnostic sigma floor."""
import sys,json,copy
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
import joint_tapes as jt
def prepare(scale,arm,root):
    f=root/'adapter.yaml';cfg=yaml.safe_load(f.read_text());base=copy.deepcopy(cfg)
    a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert a['joint_map_enu_mode']==('dataset_anchor_only' if arm=='G-anchor' else 'dataset_joint')
    assert 'dataset_diag_gnss_sigma_scale' not in a and scale in (1,2,4)
    a['dataset_diag_gnss_sigma_scale']=scale
    f.write_text(yaml.safe_dump(cfg));del a['dataset_diag_gnss_sigma_scale'];assert cfg==base
def audit(scale,arm,root,out):
    original=jt.contract; c=original();new=copy.deepcopy(c);new['gnss_sigma_floor_m']=[x*scale for x in c['gnss_sigma_floor_m']]
    jt.contract=lambda:new
    jt.audit(root,out)
    r=jt.read(out/'report.json')
    assert r['arm']==arm and len(r['GNSS_submit_epochs_ns'])==2810 and r['actual_factors']['LioAbsolute']==8624
    assert r['map_count']==(0 if arm=='G-anchor' else jt.read(root/'input.json')['/map/prior_pose']['count'])
    r.update(gnss_sigma_floor_scale=scale,gnss_sigma_floor_enu_m=new['gnss_sigma_floor_m'],diagnostic_profile_only=True)
    jt.write(out/'report.json',r)
if __name__=='__main__':
    mode,scale,arm,*paths=sys.argv[1:]
    assert int(scale) in (1,2,4)
    (prepare if mode=='prepare' else audit)(int(scale),arm,*map(Path,paths))
