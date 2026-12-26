#!/usr/bin/env python3
"""Extend only the final, frozen common-HF three-label 25 ms predicates."""
import hashlib,json,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
LOCK=json.loads((HERE/'common-association-source-lock.json').read_text())
def sha_bytes(data):return hashlib.sha256(data).hexdigest()
def predicates(variable):
    match=[f['frozen_predicate'] for f in LOCK['files'].values() if f['variable']==variable]
    assert len(match)==1,variable
    old=match[0]
    assert old==f'  if ({variable} == "LioAbsolute" || {variable} == "GNSS_fixed" || {variable} == "GNSS_heading") {{'
    new=old.replace(') {',f' || {variable} == "OEM7_position") {{')
    return old,new
def extend(s,variable):
    old,new=predicates(variable)
    assert s.count(old)==1 and s.count(new)==0,(variable,'final three-label common association anchor changed')
    t=s.replace(old,new,1)
    assert t.replace(new,old,1)==s
    return t
def main(root,out):
    out.parent.mkdir(parents=True,exist_ok=True)
    q=dict(source_lock=LOCK,files={},budget_s=.025,labels=LOCK['new_labels'],promotion=False,preflight_pass=False,patch_pass=False)
    def save():out.write_text(json.dumps(q,indent=2)+'\n')
    staged=[]
    try:
        # Attest both complete source files before writing either. Preserve enough non-secret
        # evidence for diagnosing a future drift without silently adapting the anchor.
        for name,rule in LOCK['files'].items():
            f=root/rule['path'];raw=f.read_bytes();s=raw.decode('utf-8')
            old,new=predicates(rule['variable'])
            row=dict(path=rule['path'],before=sha_bytes(raw),expected_before=rule['sha256'],actual_predicate_lines=[x for x in s.splitlines() if 'LioAbsolute' in x and rule['variable'] in x],old_predicate=old,new_predicate=new)
            q['files'][name]=row
            row['complete_file_identity']=row['before']==row['expected_before']
            row['marker_present']=rule['marker'] in s
            row['anchor_once']=s.count(old)==1 and s.count(new)==0
            save()
            if row['complete_file_identity'] and row['marker_present'] and row['anchor_once']:
                t=extend(s,rule['variable']).encode('utf-8')
                row['after']=sha_bytes(t)
                staged.append((f,t))
        assert len(staged)==len(LOCK['files']), 'final P2-A source fingerprint/anchor mismatch; see both file receipts'
        q['preflight_pass']=True;save()
        for f,t in staged:
            f.write_bytes(t)
            assert f.read_bytes()==t
        q['patch_pass']=True;save()
    except Exception as exc:
        q['error']=f'{type(exc).__name__}: {exc}';save();raise
if __name__=='__main__': main(*map(Path,sys.argv[1:]))
