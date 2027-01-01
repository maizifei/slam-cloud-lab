"""Read-only signed R2 result audit. Compare residuals in common fixed ENU without fitting query truth."""
import csv,sys,json
from pathlib import Path
import numpy as np
from decimal import Decimal
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def table(p):return list(csv.DictReader(p.open()))
def ns(x):return int(round(Decimal(x)*10**9))
def stats(v):
    x=np.asarray(v,float)
    if not len(x):return dict(n=0)
    return dict(n=len(x),median=float(np.median(x)),rms=float(np.sqrt(np.mean(x*x))),p95=float(np.percentile(x,95)),max=float(x.max()))
def gnss(root):
    r=read(root/'report.json');x=[a for a in table(root/'arm/run/joint_gnss_lifecycle.csv') if a['event']=='submit'];t=np.array([int(a['source_ns']) for a in x],np.int64)
    assert t.tolist()==r['GNSS_submit_epochs_ns']
    Z=np.array([[float(a['z'+k]) for k in 'xyz'] for a in x]);P=np.array([[float(a['p'+k]) for k in 'xyz'] for a in x]);S=np.array([[float(a['s'+k]) for k in 'xyz'] for a in x]);R=np.array(r['T_enu_world'])[:3,:3]
    return t,(Z-P)@R.T,np.linalg.norm((Z-P)/S,axis=1),Z@R.T+np.array(r['T_enu_world'])[:3,3]
def maps(root):
    r=read(root/'report.json');s=read(root/'arm/source.json');rows=table(root/'arm/run/map_prior_innovation.csv')
    times=np.array([x['source_ns'] for x in s['map_rows']],np.int64)
    assert len(rows)==len(times)==152 and all(x['pass']=='1' for x in rows)
    assert max(abs(ns(x['epoch'])-int(a)) for x,a in zip(rows,times))<=1000
    return times,np.array([float(x['position_m']) for x in rows]),np.array([float(x['rotation_rad']) for x in rows])
def run(g,j,m,score,out):
    gr,jr,mr=(read(x/'report.json') for x in (g,j,m));sc=read(score/'report.json')
    assert sc['actual_joint_same_gnss_epochs'] and gr['actual_factors']['GNSS_fixed']==jr['actual_factors']['GNSS_fixed']==2810
    assert jr['actual_factors']['MapAbsolute']==mr['map_factors']==152
    assert read(j/'arm/source.json')['map_rows']==read(m/'arm/source.json')['map_rows']
    tg,rg,sg,zg=gnss(g);tj,rj,sj,zj=gnss(j)
    assert np.array_equal(tg,tj) and np.max(abs(zg-zj))<1e-5
    tm,im,rm=maps(m);tjmap,ij,rjmap=maps(j);assert np.array_equal(tm,tjmap)
    ga,gb=sc['largest_fixed_gap_ns']
    mg={'all':np.ones(len(tg),bool),'before_gap':tg<=ga,'first5s_after_gap':(tg>=gb)&(tg<=gb+5*10**9),'after_gap':tg>=gb}
    mm={'all':np.ones(len(tm),bool),'before_gap':tm<=ga,'inside_gap':(tm>ga)&(tm<gb),'after_gap':tm>=gb}
    gn={}
    for k,v in mg.items():
        gn[k]=dict(G=stats(np.linalg.norm(rg[v],axis=1)),J=stats(np.linalg.norm(rj[v],axis=1)),G_normalized=stats(sg[v]),J_normalized=stats(sj[v]),J_mean_enu_m=rj[v].mean(axis=0).tolist() if v.any() else None,G_mean_enu_m=rg[v].mean(axis=0).tolist() if v.any() else None)
    ma={k:dict(M_position=stats(im[v]),J_position=stats(ij[v]),M_rotation=stats(rm[v]),J_rotation=stats(rjmap[v]),fraction_J_larger=float(np.mean(ij[v]>im[v])) if v.any() else None) for k,v in mm.items()}
    out.mkdir(parents=True,exist_ok=True)
    result=dict(stage='Map-4X-R2-independent-observation-conflict-diagnostic',gnss_epoch_exact=True,gnss_measurement_same_ENU=True,map_epoch_exact=True,gnss_innovation=gn,map_innovation=ma,score_reference=sc['scores'],note='innovation residuals are not independent truth errors or calibrated NIS; diagnostic only, no auto tuning',promotion=False)
    write(out/'report.json',result);print(json.dumps({k:v for k,v in result.items() if k!='score_reference'},indent=2))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
