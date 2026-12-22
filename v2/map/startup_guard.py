"""Fail-closed approval of an offline startup proposal, not an estimator pose."""
import math
from pathlib import Path
from yaw_search import distinct, wrap
from native import digest, read, require, write

def decision(q,r):
    best=q['best'];second=q['distinct_runner_up']
    a=float(best['support_0p5']);require(math.isfinite(a) and 0<=a<=1,'invalid best support')
    if second is None:
        require(q['distinct_margin'] is None,'missing distinct candidate margin')
        expected=False;reason='no_distinct_candidate'
    else:
        b=float(second['support_0p5']);margin=a-b
        require(0<=b<=a and math.isfinite(margin) and abs(float(q['distinct_margin'])-margin)<1e-12 and distinct(best['offset'],second['offset'],r),'invalid distinct score')
        expected=a>=r['min_startup_support'] and margin>=r['min_distinct_margin']
        reason='approved' if expected else 'low_support' if a<r['min_startup_support'] else 'ambiguous'
    require(type(q['startup_screen_pass']) is bool and q['startup_screen_pass']==expected,'proposal gate inconsistent')
    return expected,reason

def approve(proposal,map_path,packets,prior_path,r):
    q=read(proposal/'yaw-search.json');src=proposal/'yaw-seed.txt';dst=proposal/'approved-seed.txt'
    require(not dst.exists(),'approval must be written once in a fresh result directory')
    stamps=[int(l.split()[1]) for l in (packets/'packets.txt').read_text().splitlines()]
    require(q['startup_stamps_ns']==stamps and len(stamps)==5 and q['map_sha256']==digest(map_path) and q['packet_manifest_sha256']==digest(packets/'packets.txt') and q['original_seed_sha256']==digest(prior_path) and q['seed_sha256']==digest(src),'proposal source identity')
    prior=list(map(float,prior_path.read_text().split()));seed=list(map(float,src.read_text().split()));offset=q['best']['offset']
    require(len(prior)==len(seed)==6 and len(offset)==4 and all(map(math.isfinite,[*prior,*seed,*offset])),'invalid proposed seed')
    require(prior[3:5]==seed[3:5]==[0.,0.] and all(abs(x)<=limit for x,limit in zip(offset[:3],(2,2,1))) and -180<=offset[3]<180,'proposal outside locked search geometry')
    require(all(abs(seed[i]-(prior[i]+offset[i]))<1e-10 for i in range(3)) and abs(wrap(seed[5]-prior[5]-offset[3]))<1e-10,'seed does not match scored proposal')
    ok,reason=decision(q,r)
    if ok:dst.write_bytes(src.read_bytes())
    result=dict(approved=ok,reason=reason,proposal_sha256=digest(src),approved_seed_sha256=digest(dst) if ok else None,promotion=False)
    write(proposal/'startup-approval.json',result)
    return result
