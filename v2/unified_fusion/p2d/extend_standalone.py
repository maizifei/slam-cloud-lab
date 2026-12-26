#!/usr/bin/env python3
"""Exact C2 post-OEM7 source hashes; extend BOTH strict association paths."""
import hashlib,json,sys
from pathlib import Path
LOCK={
 'holistic_fusion/src/lib/GraphManager.cpp':('c80655d3ffa65b5d3ace81ae6187b474af2699021ca683a40502824a0a0d3a3a','measurementName'),
 'holistic_fusion/src/lib/TimeGraphKeyBuffer.cpp':('5c66b57d4deed1d19f3b3f1171c4ca8bb75ffe770afee402842dec928e6c04ae','callingName')}
def digest(b):return hashlib.sha256(b).hexdigest()
def main(root,out):
    staged=[];q=dict(budget_s=.025,files={},promotion=False)
    for path,(h,var) in LOCK.items():
        f=root/path;b=f.read_bytes();assert digest(b)==h,path
        old=f'  if ({var} == "LioAbsolute" || {var} == "GNSS_fixed" || {var} == "GNSS_heading" || {var} == "OEM7_position") {{'
        new=old.replace(') {',f' || {var} == "GNSS_standalone") {{')
        s=b.decode();assert s.count(old)==1 and s.count(new)==0,path
        t=s.replace(old,new,1);assert t.replace(new,old,1)==s
        staged.append((f,t.encode()));q['files'][path]=dict(before=h,after=digest(t.encode()),old=old,new=new)
    for f,b in staged:f.write_bytes(b)
    q['pass']=True;out.write_text(json.dumps(q,indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
