#!/usr/bin/env python3
"""Extend the existing strict common-HF 25 ms branch to OEM7, preserving its semantic label."""
import hashlib,json,sys
from pathlib import Path
def sha(x):return hashlib.sha256(x.encode()).hexdigest()
def extend(s,variable):
    old=f'if ({variable} == "LioAbsolute" || {variable} == "GNSS_fixed") {{'
    new=f'if ({variable} == "LioAbsolute" || {variable} == "GNSS_fixed" || {variable} == "OEM7_position") {{'
    assert s.count(old)==1 and s.count(new)==0, (variable,'pinned common association anchor changed')
    t=s.replace(old,new,1)
    assert t.replace(new,old,1)==s
    return t
def main(root,out):
    p=root/'holistic_fusion/src/lib'; results={}
    for name,v,anchor in [('GraphManager.cpp','measurementName','absoluteAssociationLimitS = 0.025'),('TimeGraphKeyBuffer.cpp','callingName','writeInBufferMutex_')]:
        f=p/name;s=f.read_text();assert anchor in s
        t=extend(s,v);f.write_text(t)
        results[name]=dict(before=sha(s),after=sha(t),only_change='include OEM7_position in existing strict path')
    out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(dict(files=results,budget_s=.025,labels=['LioAbsolute','GNSS_fixed','OEM7_position'],promotion=False),indent=2)+'\n')
if __name__=='__main__': main(*map(Path,sys.argv[1:]))
