"""Common-epoch nominal D07 score of actual Q schedule replays.
No scoring-based selection of frames/anchors or runtime corrections."""
import json,sys,csv
from pathlib import Path
import numpy as np,yaml
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4q'))
from nominal_score import read,write,sha,Series,tum,ref_series,anchor,error,agg,NS
def main(H,full,blackout,adaptive,asset,reference,native,paired,out):
    h=H/'arm';arms={k:v/'arm' for k,v in zip(('full-rate','blackout','adaptive'),(full,blackout,adaptive))}
    a=arms['full-rate'];ro=read(a/'roster.json');Q=read(a/'bag-input.json');ap=read(a/'anchor-plan.json')
    rep=read(asset/'map-report.json');assert rep['map_pcd_sha256']==sha(asset/'map.pcd')==ap['map_sha256']
    boot=ap['bootstrap_ns'];A=np.array(ap['source_bootstrap']['T_map_imu_at_bootstrap'])
    q=read(paired/'report.json');assert q['controlled_blackout_recovery_gate'] and not q['adaptive_diagnostic_gate']
    win=q['arms']['blackout']['schedule']['controlled_window_ns'];assert win==[boot+20*NS,boot+50*NS]
    X={'LIO':tum(h/'run/lio_local.tum'),'H':tum(h/'run/hf_local.tum')}
    B={}
    for k,s in X.items():P,g=s.at(boot);assert P is not None;B[k]=A@np.linalg.inv(P)
    for k,v in arms.items():
        assert read(v/'roster.json')==ro and read(v/'anchor-plan.json')==ap and read(v/'bag-input.json')==Q
        assert sha(v/'run/lio_local.tum')==sha(h/'run/lio_local.tum')
        X[k]=tum(v/'run/hf_local.tum');B[k],R=anchor(v);assert np.max(abs(R-A))<1e-7
    S=ref_series(reference,np.array(rep['origin_in_nominal_map']))
    e=yaml.safe_load((native/'params.yaml').read_text())['/**']['ros__parameters']['lio.extrinsic.lidar_imu']
    E=np.eye(4);E[:3,3]=e[:3];E[:3,:3]=np.array(e[3:]).reshape(3,3,order='F')
    windows={'all':lambda t:True,'pre_blackout':lambda t:t<win[0],'blackout_30s':lambda t:win[0]<=t<win[1],
      'recovery_first_5s':lambda t:win[1]<=t<win[1]+5*NS,'recovery_5_to_30s':lambda t:win[1]+5*NS<=t<win[1]+30*NS,
      'remainder':lambda t:t>=win[1]+30*NS}
    data=[];excluded=0
    for r in ro:
        t=int(r['source_ns']);R,g=S.at(t);v={k:s.at(t)[0] for k,s in X.items()}
        if R is None or any(P is None for P in v.values()):excluded+=1;continue
        T={k:B[k]@P for k,P in v.items()}
        data.append(dict(source_ns=t,metrics={f:{k:error(P,G) for k,P in T.items()} for f,G in [('reference_as_imu',R),('reference_as_lidar',R@np.linalg.inv(E))]},
          reference_free_delta_to_full={k:error(T[k],T['full-rate']) for k in ('blackout','adaptive')}))
    assert len(data)==727 and not excluded
    G={}
    for win0,cond in windows.items():
        rr=[r for r in data if cond(r['source_ns'])]
        G[win0]=dict(n=len(rr),nominal={f:{k:agg([r['metrics'][f][k] for r in rr]) for k in X} for f in ('reference_as_imu','reference_as_lidar')},
            reference_free_delta_to_full={k:agg([r['reference_free_delta_to_full'][k] for r in rr]) for k in ('blackout','adaptive')})
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',dict(stage='Map-4R-D07-schedule-score',common_epochs=len(data),groups=G,
      source_only_controlled_window_ns=win,reference_frame_uncertified=True,one_known_anchor_no_fit=True,reference_only_after_replay=True,formal_accuracy=False,promotion=False))
    print(json.dumps({k:{'n':v['n'],'imu_3d_rms':{a:b['position_m']['rms'] for a,b in v['nominal']['reference_as_imu'].items()}} for k,v in G.items()},indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
