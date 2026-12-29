"""Map-1-C2-A: inspect the exact historical matcher tape, not an HF run.
No query truth, GNSS measurements, estimator launch, or covariance invention.
"""
import collections, hashlib, json, math, os, statistics, sys, urllib.request
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'map0'))
from audit_construction import LOCK, HERE, ck, fetch, read, sha, write

def metadata(out):
    x=LOCK['artifacts']['fixed']
    u='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(x['id'])
    with urllib.request.urlopen(urllib.request.Request(u,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as f:m=json.load(f)
    assert m['id']==x['id'] and m['name']==x['name'] and m['workflow_run']['id']==x['run']
    assert m['digest']==x['digest'] and m['size_in_bytes']==x['bytes'] and not m['expired']
    write(out,dict(id=m['id'],name=m['name'],run=m['workflow_run']['id'],digest=m['digest'],bytes=m['size_in_bytes']))

def stats(v):
    assert v and all(math.isfinite(x) for x in v)
    v=sorted(v)
    return dict(n=len(v),minimum=v[0],median=statistics.median(v),p95=v[math.ceil(.95*len(v))-1],maximum=v[-1])

def audit(root,out):
    p=fetch('fixed',root)
    # GNSS stream remains unopened except byte hashing as required by archive attestation.
    ck(p/'sensor/local.txt',LOCK['local_sha256'])
    index=HERE/'scan-index.json'
    ck(index,read(HERE/'MAP0_A_R1_RESULTS.json')['scan_index_sha256'])
    idx=read(index);assert not idx['precomputed_seeds_included']
    bytime={int(x['source_ns']):x['sha256'] for x in idx['packets']}
    assert len(bytime)==587
    times=[int(s.split()[0]) for s in (p/'sensor/local.txt').read_text().splitlines()]
    assert len(times)==5867 and all(a<b for a,b in zip(times,times[1:]))
    time_set=set(times)
    tape=read(p/'map-replay.json')
    assert tape['approval']['approved'] and len(tape['maps'])==547
    assert tape['source']=='measured C2 real DDS dispatch, frozen not live matcher'
    geo=read(p/'georef.json')
    assert geo['qualified'] and geo['source_sequence']=='construction_seq1'
    assert geo['map_sha256']==LOCK['map_sha256'] and not geo['query_fit'] and not geo['checkpoint_fit'] and not geo['query_truth_read']
    epochs=[];delivery=[];ages=[];rms=[];overlap=[];geometry=[];missing=0;cov_status=collections.Counter();eligible=0
    for j in tape['maps']:
        r=j['record'];z=r['measurement'];t=int(j['source_ns']);a=int(j['delivery_ns']);l=int(j['latest_lio_ns'])
        assert r['schema_version']=='map-observation-v0.1-offline' and r['clock_domain']=='dataset_local_lio_state_stamp'
        assert r['map_id']==geo['map_id'] and r['map_sha256']==geo['map_sha256']
        assert r['parent_frame']=='prior_map' and r['child_frame']=='imu' and int(r['stamp_ns'])==t
        assert t in time_set and bytime[t]==r['source_cloud_sha256'] and t<=l<=a
        assert r['observation_valid'] and r['reason']=='accepted'
        assert len(z['position_m'])==3 and len(z['orientation_xyzw'])==4 and all(map(math.isfinite,z['position_m']+z['orientation_xyzw']))
        assert abs(math.sqrt(sum(x*x for x in z['orientation_xyzw']))-1)<1e-5
        g=r['quality'];e=g['scaled_geometry_eigenvalues']
        assert len(e)==6 and all(math.isfinite(x) and x>=0 for x in e)
        assert 0<=g['overlap']<=1 and g['rmse_m']>=0
        assert 'not covariance' in g['geometry_scope']
        epochs.append(t);delivery.append(a);ages.append((a-t)/1e6);rms.append(g['rmse_m']);overlap.append(g['overlap']);geometry.append(min(e))
        missing+=z['covariance_6x6'] is None;cov_status[r['covariance_status']]+=1;eligible+=r['fusion_eligible']
    assert all(a<b for a,b in zip(epochs,epochs[1:])) and all(a<b for a,b in zip(delivery,delivery[1:]))
    # This is explicitly a frozen input inventory, never an admission signal.
    assert missing==len(epochs)==cov_status['unqualified'] and eligible==0
    report=dict(stage='Map-1-C2-A',historical_real_matcher_tape_verified=True,map_source='construction_seq1',
        query='construction_seq2',map_sha256=LOCK['map_sha256'],artifact_id=LOCK['artifacts']['fixed']['id'],
        pose_epochs=len(epochs),exact_lio_epoch_and_scan_hash=len(epochs),strict_monotonic=True,normalized_quaternion=len(epochs),
        source_delivery_ms=stats(ages),within_fixture_500ms=sum(a<=500 for a in ages),
        map_observation_spacing_s=stats([(b-a)/1e9 for a,b in zip(epochs,epochs[1:])]),
        matcher_rmse_m=stats(rms),overlap=stats(overlap),geometry_min_eigenvalue_surrogate=stats(geometry),
        missing_covariance=missing,covariance_status=dict(cov_status),historically_fusion_eligible=eligible,
        historical_georef_no_query_fit=True,historical_georef_not_new_map_world_certificate=True,
        runtime_alignment_qualified=False,covariance_qualified=False,current_native_live_source_qualified=False,
        hf_factor_test_started=False,ready_for_real_hf_fusion=False,formal_accuracy_admission=False,promotion=False,
        blockers=['map covariance absent; do not turn geometry eigenvalues into covariance',
                  'fixed world/map binding needs independent full-SE3 certificate for current HF state and source',
                  'current native frontend and live observation timing not yet verified',
                  'Map-1-C1 actual graph gate must pass before any C2 factor replay'])
    write(out,report)
    print(json.dumps(report,indent=2,allow_nan=False))
if __name__=='__main__':
    if sys.argv[1]=='metadata':metadata(Path(sys.argv[2]))
    elif sys.argv[1]=='audit':audit(Path(sys.argv[2]),Path(sys.argv[3]))
    else:raise ValueError(sys.argv[1])
