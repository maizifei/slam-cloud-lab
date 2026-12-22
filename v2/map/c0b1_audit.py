"""Check native graph receipts, not merely calls made by fixture."""
import json,math,sys
from pathlib import Path
p=Path(sys.argv[1])
result={}
for arm in ('map_off','map_on'):
    lines=(p/(arm+'.log')).read_text().splitlines()
    def rec(tag):return [l.split(',') for l in lines if l.startswith(tag+',')]
    a=rec('HF_C0B_MAP');diag=[x for x in rec('HF_DIAG_FACTOR') if x[1]=='MapAbsolute']
    upd=rec('HF_C0B_UPDATE');res=rec('C0B_RESULT')
    assert len(res)==1 and res[0][1]==arm
    _,_,count,last,t,x,y,z=res[0];last,t,x,y,z=map(float,(last,t,x,y,z))
    assert all(math.isfinite(v) for v in (last,t,x,y,z)) and t>last
    assert upd and all(u[-1]=='1' for u in upd),'native optimizer update failure'
    if arm=='map_off':assert int(count)==0 and not a and not diag
    else:
        assert int(count)==5 and len(a)==5 and all(v[1]=='buffered' and v[4:]==['1','1'] for v in a),'not five fixed-map single state factors'
        stamps=[float(v[2]) for v in a]
        assert len(set(stamps))==5 and max(abs(float(v[2])-float(v[3])) for v in a)<=.025000001
        assert sum(v[3]=='buffered' for v in diag)==5 and sum(v[3]=='association_rejected' for v in diag)==2
        assert any(float(u[1])>=last and u[-1]=='1' for u in upd),'no native optimizer update following last map'
    assert not any(l.startswith('HF_DIAG_FACTOR,GNSS') for l in lines)
    result[arm]=dict(map_submitted=int(count),map_buffered=len(a),association_rejected=sum(v[3]=='association_rejected' for v in diag),native_updates=len(upd),last_map_stamp_s=last,last_optimized_stamp_s=t,final_position_m=[x,y,z])
# Synthetic diagnostic only; map effect difference is reported, not used as accuracy evidence.
d=math.dist(result['map_off']['final_position_m'],result['map_on']['final_position_m'])
q=dict(experiment_id='V2-P1-07-A2-C0-B1',synthetic_native_graph_pass=True,arms=result,paired_final_delta_m=d,native_map_single_state_factors=True,association_bound_s=.025,real_dataset_fusion=False,covariance_qualified=False,gnss_enabled=False,profile_b_qualified=False,promotion=False)
(p/'qualification.json').write_text(json.dumps(q,indent=2,sort_keys=True)+'\n')
print(json.dumps(q))
