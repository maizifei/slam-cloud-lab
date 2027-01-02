"""FPV2 source-time hypotheses, identical geometry guard and unseen cohort.
Motion is compensated into the actual archived LIO IMU state, not deskewed
native frontend output. Both policies require future bracket availability
before a pose observation is eligible; no GNSS or external reference used."""
import collections,sys,tempfile
from pathlib import Path
import numpy as np
from decimal import Decimal
import yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5l'));import fpv2_causal as old
m=old.m
from deskew import indexed,compensate
def trow(p):
    r=[x.split() for x in p.read_text().splitlines() if x.strip()];t=np.array([int(Decimal(x[0])*10**9) for x in r],np.int64);v=np.array([x[1:] for x in r],float)
    assert len(t)==4911 and np.all(np.diff(t)>0);return t,v
def run(case,mp,timed,native,binding,contract,prior,out):
    out.mkdir(parents=True,exist_ok=True);q=dict(stage='input',case=case,reference_used=False,GNSS_used=False,formal_accuracy=False,formal_timing_admission=False,emitted_HF_factors=0,promotion=False)
    try:
        L=m.read(H/'INPUT_LOCK.json');NL=m.read(U/'map5n/INPUT_LOCK.json')
        for a,k,p in [(L,'map5N-FPV2-native-timed-query',timed),(L,'map5O-FPV2-clock-frame-gnss-contract',contract),(NL,'v2-c6-e1r2-ugv_transition00',native),(NL,'map5L-FPV2-'+case+'-causal-probe',prior)]:
            m.receipt.meta(a[k]);m.receipt.tree(a[k],p)
        a=m.read(timed/'report.json');c=m.read(contract/'report.json')
        assert a['stage']=='completed' and a['raw_pcd_hash_equal_count']==a['scans']==99 and a['all_span_80_120ms_if_ns'] and c['C1_source_max_end']
        roster=m.read(timed/'timed-roster.json');assert m.receipt.sha(timed/'timed-roster.json')==a['timed_roster_sha256']
        b,w,B,_,used=old.binding(case,binding);fine,_=old.source(case,mp);assert b['source_map_sha256']==m.receipt.sha(fine) and a['source_roster_sha256']==b['query_roster_sha256']
        assert m.read(native/'c6-evidence/qualification.json')['source_lock']['sha256']==a['source_lock']['source']['sha256']
        E=np.array(c['historical_extrinsic_matrix']);start=max(w[0]['heldout_indices']);initial=roster[start];summaries={}
        for policy in ('max_end','max_start'):
            folder=native/'c6-replay'/policy;d=yaml.safe_load((folder/'super_lio.yaml').read_text())['/**']['ros__parameters'];assert d['lio.sensor.ouster_time_policy']==policy
            e=d['lio.extrinsic.lidar_imu'];assert np.allclose(e[:3],E[:3,3]) and np.allclose(np.reshape(e[3:],(3,3),order='F'),E[:3,:3])
            t,v=trow(folder/'trajectory.tum');headers=[int(s)*10**9+int(ns) for s,ns in (l.split() for l in (folder/'lidar.stamps').read_text().splitlines())]
            by=indexed(headers,t,-40_000_000,20_000_000)
            def cloud(x):
                p=timed/'scans'/x['file'];assert m.receipt.sha(p)==x['sha256'];d=np.load(p);ts=d['raw_t_uint32'].astype(np.int64);assert int(ts.min())==x['t_min'] and int(ts.max())==x['t_max']
                pt=x['header_ns']+ts-(x['t_max'] if policy=='max_end' else 0)
                pts,O,z=compensate(d['xyz'],pt,by.get(x['header_ns']),t,v,E)
                if pts is not None:z.update(ready_proxy_ns=max(x['record_ns'],z['available_after_lio_state_ns']),availability_is_state_epoch_not_observed_DDS=True)
                return pts,O,z
            rows=[];A=None;Af=None;anchor=None
            with tempfile.TemporaryDirectory(prefix='map5q-') as td:
                tiles=m.Tiles(fine,Path(td))
                for x in roster:
                    idx=x['index']
                    if idx<start:continue
                    pts,O,z=cloud(x);row=dict(index=idx,header_ns=x['header_ns'],eligible_new=idx>start and idx not in used,association=z)
                    if pts is None:rows.append(row);continue
                    if idx==start:
                        match,T=m.trial(tiles,pts,B@O);row['anchor']=match
                        if T is not None:
                            Af=T@np.linalg.inv(O);A=Af.copy();anchor=dict(index=idx,state_ns=z['state_ns'],ready_proxy_ns=z['ready_proxy_ns'],T_map_imu=T.tolist())
                    elif anchor is not None:
                        for mode,S in [('fixed',Af),('feedback',A)]:
                            seed=S@O;r,T=m.trial(tiles,pts,seed)
                            r['T_seed_map_imu']=seed.tolist();r['T_output_map_imu']=(seed if T is None else T).tolist()
                            if T is not None:
                                r['correction']=m.delta(seed,T)
                                if mode=='feedback' and row['eligible_new']:A=T@np.linalg.inv(O)
                            row[mode]=r
                    rows.append(row)
                    if idx%10==0:m.write(out/(policy+'-rows.json'),rows);print(policy,idx,flush=True)
            new=[x for x in rows if x['eligible_new']];prior_window=[x for x in rows if not x['eligible_new'] and x['index']>start]
            def cohort(rr):
                z=dict(scheduled=len(rr),associated=sum(x['association']['reason']=='associated' for x in rr))
                for mode in ('fixed','feedback'):
                    rr0=[x[mode] for x in rr if mode in x];r=m.stats(rr0);r['fraction_of_scheduled']=r['split_pass']/len(rr) if rr else None;z[mode]=r
                return z
            st=cohort(new);assert len(new)==71
            ass=[x['association'] for x in rows if x['association']['reason']=='associated']
            summaries[policy]=dict(anchor=anchor,unseen=st,prior_probe_only=cohort(prior_window),max_dependency_ms=max((x['additional_dependency_delay_ns']/1e6 for x in ass),default=None),point_extrapolation_count=sum(x['extrapolated_points'] for x in ass),continuity_gate=bool(anchor and st['feedback']['fraction_of_scheduled']>=.7))
            m.write(out/(policy+'-rows.json'),rows);q['policies']=summaries;m.write(out/'report.json',q)
        q.update(stage='completed',candidate_extrinsic=E.tolist(),header_origin_confirmed=False,original_raw_unseen=m.read(prior/'report.json')['cohorts']['unseen'],all_point_times_preserved=True,policies=summaries,policy_comparison_not_physical_certification=True)
    finally:m.write(out/'report.json',q);print(__import__('json').dumps(q,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
