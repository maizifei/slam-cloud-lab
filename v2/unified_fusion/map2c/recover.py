"""Map-2-B1-R1: evaluate immutable successful arms, never replay or alter HF."""
import collections as C,csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
HERE=Path(__file__).resolve().parent;U=HERE.parent
sys.path.insert(0,str(U/'map1c3b2'))
import plan as p
sys.path.insert(0,str(U/'map1c2b4'))
from eval import load_tape
P=p.read(U/'map1c3b3/LOCAL_PLAN.json')
ARMS=('H','M-recorded','M-live-1','M-live-2')
def csvrows(path):
    with path.open() as f:return list(csv.DictReader(f))
def paired(x,y,cut):
    tx,vx=x;ty,vy=y
    # Integer ns avoids loss of sub-us precision. No extrapolation.
    selected=(tx>=ty[0])&(tx<=ty[-1]);t=tx[selected];v=vx[selected]
    assert len(t)>=.95*min(len(tx),len(ty))
    j=np.searchsorted(ty,t);exact=ty[j]==t
    lo=np.where(exact,j,j-1);hi=j
    before=t-ty[lo];after=ty[hi]-t
    # 20 Hz HF output: at most 60 ms real bracketing interval, nearest <=30 ms.
    assert np.all(before>=0) and np.all(after>=0)
    assert np.max(before+after)<=60_000_000 and np.max(np.minimum(before,after))<=30_000_000
    origin=int(ty[0]);q=(t-origin)*1e-9;grid=(ty-origin)*1e-9
    pos=np.column_stack([np.interp(q,grid,vy[:,k]) for k in range(3)])
    rot=Slerp(grid,Rotation.from_quat(vy[:,3:]))(q)
    d=np.linalg.norm(v[:,:3]-pos,axis=1);dr=np.rad2deg((Rotation.from_quat(v[:,3:]).inv()*rot).magnitude())
    pre=(t<cut)&(ty[hi]<cut);post=t>=cut
    assert pre.sum()>300 and np.max(d[pre])<.1
    assert np.sqrt(np.mean(d[pre]**2))<.005 and d[pre].max()<.03 and dr[pre].max()<np.rad2deg(.03)
    def section(mask):return dict(xyz_m=stats(d[mask]),rotation_deg=stats(dr[mask]))
    return dict(common_epochs=len(t),exact_epochs=int(exact.sum()),
        exact_epoch_fraction=float(exact.mean()),interpolated_epochs=int((~exact).sum()),
        overlap_fraction=float(len(t)/min(len(tx),len(ty))),max_bracket_ms=float(np.max(before+after)/1e6),
        max_nearest_ms=float(np.max(np.minimum(before,after))/1e6),
        pre_anchor=section(pre),post_anchor=section(post),whole=section(np.ones(len(t),bool)))
def read_producer(path):
    a=[json.loads(x) for x in path.read_text().splitlines()]
    assert len(a)==562 and len({x['source_ns'] for x in a})==562
    return {x['source_ns']:x for x in a}

def stats(v):
    v=np.array(v);assert len(v) and np.isfinite(v).all()
    return dict(n=len(v),rms=float(np.sqrt(np.mean(v*v))),p95=float(np.percentile(v,95)),max=float(v.max()))

def compare(root,out):
    paths={arm:root/arm/'arm' for arm in ARMS}
    reports={arm:p.read(o/'B1-report.json') for arm,o in paths.items()};assert all(x['passed'] for x in reports.values())
    for k,r in reports.items():
        assert not r['query_truth_read'] and not r['promotion'] and not r['formal_accuracy_admission']
        expected={'LioAbsolute':5864,'MapAbsolute':{'H':0,'M-recorded':547,'M-live-1':265,'M-live-2':265}[k],'GNSS_fixed':0}
        assert r['actual_graph_factors']==expected
        with (paths[k]/'run/hf.log').open(errors='replace') as f:
            observed=C.Counter(line.split('HF_DIAG_FACTOR,',1)[1].split(',')[0] for line in f if 'HF_DIAG_FACTOR,' in line)
        assert sum(observed.values())==sum(expected.values()) and all(observed[n]==v for n,v in expected.items())
    assert all(x['sensor_CDR']==P['imu_lio_fingerprints'] for x in reports.values())
    assert reports['M-live-1']['scan_CDR']==reports['M-live-2']['scan_CDR']
    assert reports['M-recorded']['anchor_CDR']==reports['M-live-1']['anchor_CDR']==reports['M-live-2']['anchor_CDR']
    assert len({x['core_sha256'] for x in reports.values()})==1
    assert reports['M-live-1']['normalized_adapter']==reports['M-recorded']['normalized_adapter']==reports['M-live-2']['normalized_adapter']
    h=json.loads(json.dumps(reports['M-live-1']['normalized_adapter']))
    ac=h['/rtk_hf_estimator']['ros__parameters']['adapter'];ac.update(enable_map=False,map_recorded_prior_only=False);ac.pop('map_b1_report_sha256')
    assert h==reports['H']['normalized_adapter']
    tr={arm:load_tape(o/'run/hf_local.tum') for arm,o in paths.items()}
    bind={k:np.array(reports[k]['T_map_world']) for k in ARMS if k!='H'}
    bindmax=max(float(np.max(abs(v-bind['M-live-1']))) for v in bind.values());assert bindmax<1e-5
    # All comparisons are in native world, with no spatial alignment. The fixed
    # timeline is the first (map) arm's actual timestamps, not a resampled fit.
    assert all(np.array_equal(tr['M-recorded'][0],tr[k][0]) for k in ('M-live-1','M-live-2'))
    def pair(u,v):
        return paired(tr[u],tr[v],P['approval_ns'])
    pairs={u+'__vs__'+v:pair(u,v) for u,v in [('M-recorded','H'),('M-live-1','H'),('M-live-2','H'),('M-live-1','M-recorded'),('M-live-2','M-recorded'),('M-live-2','M-live-1')]}
    old={int(x['source_ns']):x for x in p.read(paths['M-recorded']/'source.json')['map_rows']};assert len(old)==547
    live={k:read_producer(paths[k]/'run/producer.jsonl') for k in ('M-live-1','M-live-2')}
    assert set(live['M-live-1'])==set(live['M-live-2']) and set(old).issubset(live['M-live-1'])
    extra=set(live['M-live-1'])-set(old);assert len(extra)==15
    compare_observations={}
    for k,rows in live.items():
        sent={t:x for t,x in rows.items() if x['reason']=='published'}
        dp=[];dr=[];ts=sorted(set(sent)&set(old))
        for t in ts:
            x,y=sent[t],old[t];z=y['record']['measurement'];assert x['source_scan_sha256']==y['record']['source_cloud_sha256']
            dp.append(np.linalg.norm(np.array(x['position_m'])-z['position_m']))
            dr.append(np.rad2deg((Rotation.from_matrix(np.array(x['T_map_imu'])[:3,:3]).inv()*Rotation.from_quat(z['orientation_xyzw'])).magnitude()))
        compare_observations[k]=dict(archived_denominator=547,matched_published=len(ts),position_m=stats(dp),rotation_deg=stats(dr),
            additional_15_decisions=dict(C.Counter(rows[t]['reason'] for t in extra)),
            additional_15_actual_map_factors=sum(any(abs(float(z['epoch'])-t/1e9)<=1e-6 and z['event']=='submit' for z in csvrows(paths[k]/'run/map_prior_decisions.csv')) for t in extra))
    x,y=live['M-live-1'],live['M-live-2'];both=[t for t in x if x[t]['reason']==y[t]['reason']=='published']
    delta=[np.max(abs(np.array(x[t]['T_map_imu'])-y[t]['T_map_imu'])) for t in both]
    assert both and max(delta)<1e-5
    repeat=dict(both_published=len(both),same_decisions=sum(x[t]['reason']==y[t]['reason'] for t in x),
        matrix_difference_max=float(max(delta)),different_runner_timing_not_ranked=True)
    continuity={k:stats(np.linalg.norm(np.diff(x[1][:,:3],axis=0),axis=1)) for k,x in tr.items()}
    result=dict(stage='Map-2-B1-R1',source_run=52500694524,passed=True,arm_reports=reports,same_sensor_CDR=True,same_live_scan_CDR=True,same_map_anchor_CDR=True,
        max_binding_difference=bindmax,paired_raw_HF_world=pairs,raw_HF_steps_m=continuity,source_observations=compare_observations,
        live_repeatability=repeat,live_coverage_screen_pass_all=all(reports[k]['coverage_screen_pass'] for k in live),expected_scans=562,archived_observations=547,additional_live_epochs=sorted(extra),
        fixed_epoch_interpolation=True,no_spatial_alignment=True,no_query_truth=True,comparison_not_accuracy=True,formal_accuracy_admission=False,promotion=False)
    out.parent.mkdir(parents=True,exist_ok=True);p.write(out,result);print(json.dumps(result,indent=2))

if __name__=='__main__':compare(Path(sys.argv[1]),Path(sys.argv[2]))
