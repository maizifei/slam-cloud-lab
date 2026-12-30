"""A7 time-causal offline H0-based seed shadow; no reference or map->HF path.
Use only prior completed accepted observations. A past HF witness is bridged
to the exact cloud state via a very recent past native high-rate pose.
"""
import sys,collections,json
from pathlib import Path
import numpy as np
from common import hf_tape,pose,lines,read,write,stats,delta
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4d'))
from map_diagnostic import setup,data,solve_guard,g,support
def main(ds,case,native,old,a5,h0,mappath,out):
    r,roster,base,m=setup(ds,case,native,old,mappath);a=read(a5/'report.json');ar=lines(a5/'rows.jsonl')
    assert a['dataset']==ds and a['map_case']==case and len(ar)==len(roster)
    hr=read(h0/'arm/H0-report.json');assert hr['dataset']==ds and hr['all_absolute_sources_off'] and hr['raw_imu_callback_exact'] and hr['lio_pose_callback_exact']
    HT=hf_tape(h0);hi=lines(native/'imu-odom.jsonl');ht=np.array([x['stamp_ns'] for x in hi],np.int64);assert np.all(np.diff(ht)>0)
    A=np.array(r['anchor']['T_map_lio']);pending=[];last=None;records=[];nproxy=0
    for x,y,v in zip(roster,base,ar):
        assert x['bin']==v['bin'] and x['stamp_ns']==v['stamp_ns']
        if not y['attempted']:
            records.append(dict(bin=x['bin'],stamp_ns=x['stamp_ns'],attempted=False,status=y['status']));continue
        t=x['stamp_ns'];available=x['available_mono_ns'];L=pose(x['pose_xyzw']);P=None;witness=None
        # 50 ms state-domain lookback, not a measured callback latency bound.
        i=int(np.searchsorted(HT.t,t-50_000_000,'right'))-1
        if i>=0 and t-HT.t[i]<=150_000_000:
            w=int(HT.t[i]);j=int(np.searchsorted(ht,w,'right'))-1
            if j>=0 and w-ht[j]<=15_000_000 and hi[j]['recv_mono_ns']<=available:
                P=pose(HT.v[i])@np.linalg.inv(pose(hi[j]['pose']))@L
                witness=dict(hf_witness_ns=w,source_high_witness_ns=int(ht[j]),source_high_receive_ns=hi[j]['recv_mono_ns'],hf_age_ns=t-w)
                nproxy+=1
        eligible=[p for p in pending if p['t']<t and p['avail']<=available]
        if eligible:last=max(eligible,key=lambda p:p['t']);pending=[p for p in pending if p['t']>last['t']]
        if last is None:seed=A@L;route='fixed_initial'
        elif P is not None and last['P'] is not None:
            seed=last['S']@np.linalg.inv(last['P'])@P;route='HF_shadow_relative'
        else:
            seed=last['S']@np.linalg.inv(last['L'])@L;route='LIO_fallback'
        S,st=solve_guard(m,data(native,x),seed)
        z=dict(bin=x['bin'],stamp_ns=t,attempted=True,status=st['reason'],route=route,witness=witness,
              earlier_accepted_stamp_ns=last['t'] if last else None,earlier_result_available_ns=last['avail'] if last else None,
              source_available_ns=available,geometry=st,T_map_imu=S.tolist() if S is not None else None,seed_T_map_imu=seed.tolist(),
              A5_status=v['status'],A3_status=y['status'])
        if S is not None:pending.append(dict(t=t,avail=available+250_000_000,S=S,P=P,L=L))
        if S is not None and v['status']=='accepted':z['difference_from_A5']=delta(S,np.array(v['T_map_imu']))
        records.append(z)
    accepted=[x['stamp_ns'] for x in records if x['status']=='accepted'];after=[x['stamp_ns'] for x in records if x['stamp_ns']>r['anchor']['seed_ns']]
    common=[x for x in records if 'difference_from_A5' in x];assert sum(x['attempted'] for x in records)==r['attempted']
    rep=dict(stage='Map-4-A7',dataset=ds,map_case=case,attempted=r['attempted'],accepted=len(accepted),A5_accepted=a['accepted'],common_A5=len(common),new_vs_A5=len(accepted)-len(common),lost_vs_A5=a['accepted']-len(common),
      matched_proxy_count=nproxy,dispositions=dict(collections.Counter(x['status'] for x in records)),routes=dict(collections.Counter(x['route'] for x in records if x['attempted'])),
      common_pose_delta_m=stats([x['difference_from_A5']['m'] for x in common]),edge_inclusive_outage_s=float(max(np.diff([r['anchor']['seed_ns'],*accepted,after[-1]]))/1e9),
      A5_outage_s=a['postseed_outage_edge_inclusive_max_s'],fixed_shadow_processing_delay_ms=250,hf_state_lookback_ms=50,hf_age_max_ms=150,source_bridge_age_max_ms=15,
      state_epoch_causal_only_not_live_callback_timing=True,H0_calibration_pending=True,no_reference_access=True,no_HF_feedback=True,hf_factor_admission=False,formal_accuracy=False,promotion=False)
    out.mkdir(exist_ok=True,parents=True)
    with (out/'rows.jsonl').open('w') as f:
        for x in records:f.write(json.dumps(x,allow_nan=False)+'\n')
    write(out/'report.json',rep);print(rep,flush=True)
if __name__=='__main__':
    main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
