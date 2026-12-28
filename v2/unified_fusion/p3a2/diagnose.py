"""Archived Campus source/observation diagnosis: no estimator adaptation or reference admission."""
import csv,json,sqlite3,struct,sys
from pathlib import Path
import numpy as np

def stat(x):
 x=np.asarray(x,float)
 return dict(n=len(x),rms=float(np.sqrt(np.mean(x*x))),median=float(np.median(x)),p95=float(np.quantile(x,.95)),maximum=float(np.max(x)))
def read(p):return json.loads(Path(p).read_text())
def gnss(root):
 db=next((root/'full').glob('*.db3'))
 c=sqlite3.connect(db)
 a=[]
 for record,b in c.execute("select m.timestamp,m.data from messages m join topics t on t.id=m.topic_id where t.name='/rtk/fixed' order by m.timestamp"):
  assert b[:4]==b'\0\1\0\0'
  sec,ns,n=struct.unpack_from('<iII',b,4);assert 0<=ns<10**9 and n>0
  i=16+n;assert b[i-1]==0
  status=struct.unpack_from('<b',b,i)[0];i+=1
  i+=(-(i-4))%2;service=struct.unpack_from('<H',b,i)[0];i+=2
  i+=(-(i-4))%8
  v=struct.unpack_from('<12dB',b,i);assert i+97==len(b)
  a.append([sec+ns/1e9,record/1e9,status,service,*v])
 a=np.asarray(a);assert len(a)==1204 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
 return a

def enu(a):
 lat,lon=np.deg2rad(a[:,4]),np.deg2rad(a[:,5]);h=a[:,6];e2=6.69437999014e-3
 n=6378137/np.sqrt(1-e2*np.sin(lat)**2)
 x=np.column_stack(((n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),(n*(1-e2)+h)*np.sin(lat)))
 l,p=lon[0],lat[0];r=np.array([[-np.sin(l),np.cos(l),0],[-np.sin(p)*np.cos(l),-np.sin(p)*np.sin(l),np.cos(p)],[np.cos(p)*np.cos(l),np.cos(p)*np.sin(l),np.sin(p)]])
 return (x-x[0])@r.T
def interp(x,t):
 ts=x[:,0];j=np.searchsorted(ts,t).clip(1,len(ts)-1);ok=(t>=ts[0])&(t<=ts[-1])&(ts[j]-ts[j-1]<=.2)
 return np.column_stack([np.interp(t,ts,x[:,i]) for i in (1,2,3)]),ok
def fit(x,y):
 u,_,v=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)));d=np.eye(3);d[-1,-1]=np.linalg.det(u@v);r=u@d@v;return r,y.mean(0)-x.mean(0)@r
def cmp(x,y,train):
 r,b=fit(x,y);ra,ba=fit(x[train],y[train]);return dict(all_fit=stat(np.linalg.norm(x@r+b-y,axis=1)),early_fit_training=stat(np.linalg.norm(x[train]@ra+ba-y[train],axis=1)),disjoint_holdout=stat(np.linalg.norm(x[~train]@ra+ba-y[~train],axis=1)),training_n=int(train.sum()),validation_n=int((~train).sum()))
def main(tape,root,out):
 tape,root=Path(tape),Path(root);a=gnss(tape);t=a[:,0];g=enu(a)
 with (tape/'private-reference.csv').open() as f:ref=np.array([[float(z[k]) for k in ('timestamp','x','y','z')] for z in csv.DictReader(f)])
 lio=np.loadtxt(tape/'native_lio.tum')
 r,ok=interp(ref,t);l,ok2=interp(lio,t);sel=ok&ok2&(a[:,2]>=0)&(a[:,16]>0)&(a[:,7]>0)&(a[:,11]>0)&(a[:,15]>0)
 tt=t[sel];assert len(tt)>900
 train=tt<=tt[0]+90;assert train.sum()>50 and (~train).sum()>800
 data=dict(stage='P3-A2',diagnostic_only=True,formal_accuracy_admission=False,reference_independent=False,crs_verified=False,lever_verified=False,raw_count=len(a),common_count=len(tt),record_minus_header_s=dict(**stat(a[:,1]-a[:,0]),minimum=float(np.min(a[:,1]-a[:,0])),max_abs=float(np.max(np.abs(a[:,1]-a[:,0]))),p95_abs=float(np.quantile(np.abs(a[:,1]-a[:,0]),.95))),covariance_diagonal_sigma_m={k:stat(np.sqrt(a[sel,i])) for k,i in [('east',7),('north',11),('up',15)]},gnss_to_reference=cmp(g[sel],r[sel],train),gnss_to_lio=cmp(g[sel],l[sel],train),lio_to_reference=cmp(l[sel],r[sel],train),arms={})
 for arm in ['unweighted','weighted','no_gnss']:
  p=root/arm/'replay';rep=read(p/'report.json');assert rep['passed'] and not rep['formal_admission']
  d=p/'C00';v=dict(summary=rep['summary'],factors=rep['factor_counts'],local_diagnostic=rep['reference_diagnostic']['full_local'])
  if arm!='no_gnss':
   with (d/'c1_gnss_pairs.csv').open() as f:pairs=[z for z in csv.DictReader(f) if z['pair_valid']=='1']
   for typ in ['all','submitted']:
    rows=[z for z in pairs if typ=='all' or z['submitted']=='1'];assert rows
    vec=lambda pre:np.array([[float(z[pre+k]) for k in 'xyz'] for z in rows])
    g1,l1,h1=vec('g'),vec('l'),vec('h')
    v[typ]=dict(n=len(rows),gnss_minus_lio_m=stat(np.linalg.norm(g1-l1,axis=1)),gnss_minus_hf_m=stat(np.linalg.norm(g1-h1,axis=1)),hf_minus_lio_m=stat(np.linalg.norm(h1-l1,axis=1)))
   v['heading_lock']= (d/'heading_alignment.txt').read_text().splitlines()[0]
  data['arms'][arm]=v
 Path(out).write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
 print(json.dumps({k:v for k,v in data.items() if k!='arms'},indent=2))
if __name__=='__main__':main(*sys.argv[1:])
