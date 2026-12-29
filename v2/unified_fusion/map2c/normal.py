"""Map-2-C1-C: determine sensitivity to PCA neighborhood scale, not threshold tuning."""
import collections as C,json,sys
from pathlib import Path
import numpy as np
from geometry import g,load,support,delta,estimate
class Variant(g.Map):
    def __init__(self,base,k):
        # Same frozen map and KD-tree; only map normal neighborhood changes.
        self.x=base.x;self.k=base.k
        d,i=self.k.query(self.x,k=k,workers=2);q=self.x[i];self.center=q.mean(axis=1)
        q=q-self.center[:,None,:];v,u=np.linalg.eigh(np.einsum('nki,nkj->nij',q,q)/k)
        self.n=u[:,:,0];radius=d[:,-1]<.65;variance=v[:,1]>1e-6;planar=v[:,0]<.15*v[:,1]
        self.ok=radius&variance&planar
        self.map_stats=dict(k=k,n=len(self.x),radius_reject=int((~radius).sum()),
            variance_reject_given_radius=int((radius&~variance).sum()),
            eigenratio_reject_given_radius_variance=int((radius&variance&~planar).sum()),
            eligible=int(self.ok.sum()),overlap_original=int((self.ok&base.ok).sum()))
        both=self.ok&base.ok
        self.map_stats['orientation_with_original_abs_cos_p05']=float(np.quantile(abs(np.einsum('ij,ij->i',self.n[both],base.n[both])),.05)) if both.any() else None
def run(root,arm,out):
    query,roster,live,base=load(root,arm)
    models={k:Variant(base,k) for k in (6,12,24)}
    assert np.array_equal(models[12].ok,base.ok) and np.max(abs(models[12].center-base.center))<1e-12
    # 6 and 24 are predeclared logarithmic neighbors of the current k=12.
    # The correspondence/rank/residual/correction/step gates stay identical.
    result={};records=[]
    for k,m in models.items():
        rows=[]
        for j,r in zip(roster,live):
            f=query/'scans'/j['scan'];g.ck(f,j['scan_sha256']);raw=g.scan(f);seed=np.array(r['seed_T_map_imu'])
            T,s=estimate(m,raw,seed);old=r['geometry']['reason']
            z=dict(source_ns=int(j['source_ns']),baseline_reason=old,reason=s['reason'],geometry=s,independent_split_pass=False)
            if k==12:assert s['reason']==old
            if T is not None:
                z['T_map_imu']=T.tolist()
                if old=='accepted':z['difference_from_online']=delta(T,np.array(r['T_map_imu']))
                if k!=12:
                    x=g.ds(raw);mask=np.floor(x).astype(np.int64).sum(axis=1)%2==0
                    a,sa=estimate(m,x[mask],seed);b,sb=estimate(m,x[~mask],seed)
                    if a is not None and b is not None:
                        ab=support(m,x[~mask],a);ba=support(m,x[mask],b);d=delta(a,b)
                        z.update(split_disagreement=d,cross_heldout_a=ab,cross_heldout_b=ba)
                        z['independent_split_pass']=bool(d['position_m']<=.1 and d['rotation_deg']<=2 and
                            all(v['full_rank'] and v['plane_fraction']>=.4 and v['plane_rms_m']<=.15 for v in (ab,ba)))
            rows.append(z)
        result[str(k)]=dict(map_stats=m.map_stats,decisions=dict(C.Counter(r['reason'] for r in rows)),
            retained=sum(r['baseline_reason']=='accepted' and r['reason']=='accepted' for r in rows),
            lost=sum(r['baseline_reason']=='accepted' and r['reason']!='accepted' for r in rows),
            newly_accepted=sum(r['baseline_reason']!='accepted' and r['reason']=='accepted' for r in rows),
            newly_accepted_split_pass=sum(r['baseline_reason']!='accepted' and r['independent_split_pass'] for r in rows))
        records.append(dict(k=k,rows=rows));print(k,result[str(k)],flush=True)
    out.mkdir(parents=True,exist_ok=True);g.write(out/'rows.json',records)
    g.write(out/'report.json',dict(stage='Map-2-C1-C',source_run=52500694524,count_per_model=562,models=result,
        unchanged_geometry_thresholds=True,query_truth_read=False,gnss_used=False,emitted_factors=0,promotion=False))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
