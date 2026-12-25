import hashlib,json,pathlib
P=pathlib.Path(__file__).parent
q=json.loads((P/'c6-fusion-profile-candidate.json').read_text())
assert not q['formal_admission'] and not q['executable_catalog']
for name,sha in q['git_blob_locks'].items():
    b=(P/name).read_bytes()
    assert hashlib.sha1(b'blob '+str(len(b)).encode()+b'\0'+b).hexdigest()==sha,name
a=json.loads((P/'c6-f2a2-d4c-receipt.json').read_text())
assert a['arms']['C1']['lio_association']['rate']==1 and a['arms']['C0']['lio_association']['rate']==0
for name in ['c6-f2a2-e2-receipt.json','c6-f2b2-receipt.json']:
    e=json.loads((P/name).read_text())
    assert not e['formal_admission']
    assert all(len(set(v))==1 for v in e['pair_hashes'].values())
    assert all(e['internal'][k]['alignment_rows']>0 for k in ['B','C1','C2'])
    assert e['internal']['B']['gnss_association_accepted']==0
    assert all(e['internal'][k]['gnss_association_accepted']==188 for k in ['C1','C2'])
assert e['outage']['accepted_gnss']==188 and e['outage']['outage_span_s']>380
assert q['configuration']['lever_candidate_m']==json.loads((P/'c6-extrinsics-lock.json').read_text())['gnss_candidate']['right']
print(json.dumps({'profile_verified':True,'formal_admission':False,'locked_files':len(q['git_blob_locks']),'outage_span_s':e['outage']['outage_span_s']}))
