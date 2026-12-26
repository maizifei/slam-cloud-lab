"""Reproduce old 16 surveyed control errors at nearest timestamps. Evaluation only."""
import bisect,csv,decimal,json,math
import coordinate_eval

def rot(q,v):
    n=math.sqrt(sum(x*x for x in q));x,y,z,w=[a/n for a in q]
    a,b,c=v
    u=(y*c-z*b,z*a-x*c,x*b-y*a)
    uv=(y*u[2]-z*u[1],z*u[0]-x*u[2],x*u[1]-y*u[0])
    return tuple(v[i]+2*(w*u[i]+uv[i]) for i in range(3))

def plus(a,b):return tuple(x+y for x,y in zip(a,b))
def tape(p,space=False):
    with p.open() as f:
        rows=(r.split() for r in f) if space else csv.reader(f)
        if not space:next(rows)
        rows=[(int(x[0]),tuple(map(float,x[1:]))) for x in rows]
    ts=[x[0] for x in rows];assert all(a<b for a,b in zip(ts,ts[1:]))
    return ts,[x[1] for x in rows]

def metrics(a,rows,old):
    origin=json.loads((a['base']/'gnss-all.json').read_text())['origin']
    align=json.loads((a['base']/'motion-init.json').read_text())['enu_hf']
    paths={'lio':(a['base']/'sensor/local.txt',True),'hf':(a['local_native']/'gnss/propagated.csv',False),
           'gnss':(a['gnss']/'gnss/enu_world.csv',False),'full':(a['full_native']/'full/enu_world.csv',False),
           'light':(a['light_native']/'light/enu_world.csv',False)}
    result={}
    for k,(p,space) in paths.items():
        ts,poses=tape(p,space)
        errors=[];dt=[];maxdiff=0.
        for row,prior in zip(rows,old['controls']):
            t=int(decimal.Decimal(row['timestamp'])*10**9)
            i=bisect.bisect_left(ts,t);assert 0<i<len(ts)
            i=min((i-1,i),key=lambda h:abs(ts[h]-t));dt.append(abs(ts[i]-t))
            pose=poses[i];b=plus(pose[:3],rot(pose[3:],(-.073,-.023,-.172)))
            if k in ('lio','hf'):b=plus(align[:3],rot(align[3:],b))
            p1=coordinate_eval.latlon_to_utm(*coordinate_eval.enu_to_latlon(b,*origin))
            ref=tuple(float(row[c]) for c in ('easting','northing','height'))
            e=tuple(x-y-h for x,y,h in zip(p1,ref,(0.,0.,48.22)));errors.append(e)
            if k in ('gnss','full','light'):
                maxdiff=max(maxdiff,max(abs(x-y) for x,y in zip(e,prior['errors']['48.22'][k])))
        assert max(dt)<=100_000_000 and maxdiff<=1e-7
        result[k]=dict(n=len(rows),xy_rmse_m=math.sqrt(sum(x*x+y*y for x,y,z in errors)/len(rows)),
            max_match_ms=max(dt)/1e6,old_max_error_vector_difference_m=maxdiff if k in ('gnss','full','light') else None,
            evaluator_only_GNSS_start_alignment=k in ('lio','hf'))
    return result
