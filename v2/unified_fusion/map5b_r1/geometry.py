"""Map-only diagnostic input qualification. No reference accuracy or live replay."""
import bisect,collections,json,math,statistics,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
def check_T(T):
    assert len(T)==4 and all(len(x)==4 for x in T) and all(math.isfinite(v) for x in T for v in x) and T[3]==[0.,0.,0.,1.]
    R=[x[:3] for x in T[:3]]
    for i in range(3):
        for j in range(3):assert abs(sum(R[k][i]*R[k][j] for k in range(3))-(i==j))<1e-6
    det=R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1])-R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0])+R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0])
    assert abs(det-1)<1e-6
def main(dataset,case,h0,matcher,out):
    out.mkdir(parents=True,exist_ok=True)
    name=f'map4-A3-R1-{dataset}-{case}';lock=receipt.read(H/'ARTIFACT_LOCK.json')
    m=receipt.meta(lock[name]);receipt.tree(lock[name],matcher)
    old=receipt.read(H.parent/'map4zc/ARTIFACT_LOCK.json');n=f'map4-H0-{dataset}-evidence';h=receipt.meta(old[n]);receipt.tree(old[n],h0)
    z=receipt.read(h0/'arm/H0-report.json');a=receipt.read(matcher/'report.json');binding=receipt.read(matcher/'fixed-binding.json')
    assert z['dataset']==a['dataset']==dataset and a['map_case']==case and binding==a['anchor'] and binding['seed_reference_derived'] and binding['physical_frame_not_certified']
    inp=receipt.read(h0/'arm/input.json');imu=inp['/livox/imu']['header_ns'];lio=inp['/lio/odom']['header_ns'];ls=receipt.read(h0/'arm/lio-roster.json')
    by={x['stamp_ns']:x for x in ls};assert lio==[x['stamp_ns'] for x in ls] and len(by)==len(ls)
    assert all(t1<t2 for t1,t2 in zip(imu,imu[1:])) and z['raw_imu_callback_exact'] and z['lio_pose_callback_exact']
    rows=[json.loads(s) for s in (matcher/'matching.jsonl').read_text().splitlines()]
    assert len([r for r in rows if r['status']=='accepted'])==a['accepted']
    trace=[];counts=collections.Counter()
    for r in rows:
        if r['status']!='accepted':continue
        t=r['stamp_ns'];check_T(r['T_map_imu']);g=r['geometry'];assert r['attempted'] and g['reason']=='accepted'
        assert (g['route']=='K12' and g['primary_reason']=='accepted') or (g['route']=='MS-fallback' and g['split']['passed'])
        item=dict(source_ns=t,T_map_imu_diagnostic=r['T_map_imu'],raw_filtered_end_ns=r['raw_filtered_end_ns'],source_available_mono_ns=r['source_available_mono_ns'],compute_ms=r['compute_ms'],geometry_frame=r['geometry_frame'],route=g['route'],split_checked='split' in g)
        if t not in by:
            item['disposition']='no_exact_LIO_epoch'
        else:
            l=by[t];delay=r['source_available_mono_ns']-l['source_receive_mono_ns']
            # A hypothetical application to the native-bag schedule; actual online release not measured.
            release=max(l['delivery_bag_ns']+max(0,delay),r['raw_filtered_end_ns'])+math.ceil(r['compute_ms']*1e6)
            left=bisect.bisect_right(imu,t)-1;right=bisect.bisect_left(imu,release)
            item.update(lio_delivery_ns=l['delivery_bag_ns'],availability_offset_ns=delay,release_proxy_ns=release,release_proxy_age_ms=(release-t)/1e6)
            if delay<0 or release<t or t<=binding['seed_ns']:reason='invalid_causal_order'
            elif left<0 or right>=len(imu):reason='no_real_IMU_bracket'
            else:
                bracket=imu[left:right+1]
                gap=max((b-c for c,b in zip(bracket,bracket[1:])),default=0)
                item.update(imu_bracket_ns=[bracket[0],bracket[-1]],max_raw_imu_gap_ms=gap/1e6)
                if gap>20_000_000:reason='raw_IMU_gap_over_20ms'
                elif release-t>250_000_000:reason='deadline_proxy_miss'
                else:reason='diagnostic_timing_candidate'
            item['disposition']=reason
        counts[item['disposition']]+=1;trace.append(item)
    accepted=[r for r in trace if r['disposition']=='diagnostic_timing_candidate'];assert len(trace)==a['accepted']
    boundary=[binding['seed_ns'],*[r['source_ns'] for r in accepted],imu[-1]]
    assert all(t1<t2 for t1,t2 in zip(boundary,boundary[1:]))
    longest=max(b-a for a,b in zip(boundary,boundary[1:]))/1e9
    release_ages=[r['release_proxy_age_ms'] for r in accepted]
    result=dict(stage='Map-5-C-geometry-timestamp-qualification',dataset=dataset,map_case=case,source_locks={name:m,n:h},archive_geometry_accepted=a['accepted'],timing_candidate_count=len(accepted),dispositions=dict(counts),longest_edge_inclusive_candidate_outage_s=longest,max_release_proxy_age_ms=max(release_ages,default=None),median_release_proxy_age_ms=statistics.median(release_ages) if release_ages else None,original_raw_IMU_max_gap_s=z['original_imu_gap_max_s'],source_imu_hypothesis=z['source_plan']['raw_imu_units_hypothesis'],reference_derived_seed=True,geometry_frame_not_certified=True,deadline_proxy_not_actual_online_latency=True,synthetic_imu=False,actual_new_HF_factors=0,formal_map_factor_admission=False,formal_accuracy=False,promotion=False)
    receipt.write(out/'candidate-roster.json',trace);receipt.write(out/'qualification.json',result);print(json.dumps(result),flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
