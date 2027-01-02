"""Independent source-only GNSS/LIO consistency; no truth, no tuning or factor admission."""
import collections,csv,json,math,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5ak'));import tape
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
def lock(name,root):
 q=R.read(H/'INPUT_LOCK.json')[name];R.meta(q);R.tree(q,root)
def ecef(lla):
 lat,lon=np.deg2rad(lla[:,:2]).T;h=lla[:,2];a=6378137.;e2=6.6943799901413165e-3;n=a/np.sqrt(1-e2*np.sin(lat)**2)
 return np.column_stack(((n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),(n*(1-e2)+h)*np.sin(lat)))
def enu(lla):
 lat,lon=np.deg2rad(lla[0,:2]);A=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
 p=ecef(lla);return (p-p[0])@A.T
def fit(p,g):
 x=p[:,:2]-p[:,:2].mean(0);y=g[:,:2]-g[:,:2].mean(0);yaw=math.atan2(float(np.sum(x[:,0]*y[:,1]-x[:,1]*y[:,0])),float(np.sum(x*y)))
 c,s=math.cos(yaw),math.sin(yaw);A=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
 return A,g.mean(0)-A@p.mean(0),math.degrees(yaw)
def metric(e):
 return dict(n=len(e),horizontal_rms_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical_rms_m=float(np.sqrt(np.mean(e[:,2]**2))))
def ledger(raw):
 p=raw/'arm/run';s=R.read(p/'adapter_summary.json');a=[];f=[];rej=[]
 for l in (p/'hf.log').open(errors='replace'):
  if 'HF_E2BR_ASSOC,GNSS_fixed,' in l:
   n,t,k,dt,g,ok=l.split('HF_E2BR_ASSOC,',1)[1].strip().split(',');a.append((round(float(t)*1e6),int(ok)))
  if 'HF_DIAG_FACTOR,GNSS_fixed,' in l:
   n,t,state,k,dt=l.split('HF_DIAG_FACTOR,',1)[1].strip().split(',');(f if state=='buffered' else rej).append(round(float(t)*1e6))
 assert collections.Counter(a)==collections.Counter([(t,1) for t in f]+[(t,0) for t in rej])
 rows=list(csv.DictReader((p/'c1_gnss_pairs.csv').open()));submitted=[r for r in rows if r['submitted']=='1'];assert len(submitted)==s['gnss_submitted']
 keys=set(f+rej);missing=[r for r in submitted if min((abs(round(float(r['timestamp'])*1e6)-t) for t in keys),default=10**12)>10]
 assert len(missing)==len(submitted)-len(f)-len(rej)
 q=dict(adapter_submitted=len(submitted),graph_buffered=len(f),graph_association_rejected=len(rej),unexplained_no_graph_ledger=len(missing),exact_graph_ledger_gate=not missing,graph_gate_not_relaxed=True)
 if missing:
  t=np.array([float(r['timestamp']) for r in missing]);xyz=np.array([[float(r[k]) for k in ('gx','gy','gz')] for r in missing]);sg=np.array([[float(r[k]) for k in ('raw_sx','raw_sy','raw_sz')] for r in missing])
  q.update(missing_start_s=float(t[0]),missing_end_s=float(t[-1]),missing_span_s=float(t[-1]-t[0]),same_reported_xyz=bool(np.all(xyz==xyz[0])),sigma_min_m=sg.min(0).tolist(),sigma_max_m=sg.max(0).tolist(),missing_epochs_s=t.tolist())
 return q
def run(ds,seq,source,raw,out):
 out.mkdir(parents=True,exist_ok=True);mag=ds=='MAG4D'
 name=('map5AJ' if mag else 'map5AFR1')+'-'+ds+'-'+seq+'-native-LIO';lock(name,source);lock('map5AK-'+ds+'-'+seq+'-G-raw',raw)
 _,gnss,sourceplan,dec=tape.load_plan(ds,seq,'G-raw',source)
 assert R.read(raw/'arm/gnss-dispositions.json')==dec
 p=source/'native';q=R.read(p/'report.json');assert R.sha(p/'lio-ns.txt')==q['lio_sha256']
 rows=[l.split() for l in (p/'lio-ns.txt').read_text().splitlines()];lt=np.array([int(r[0]) for r in rows],np.int64);lp=np.array([r[1:4] for r in rows],float)
 vals=[]
 for (_,record,b),d in zip(gnss,dec):
  t,_,lla,C,good,sig=tape.fix(b)
  if good and lt[0]<=t<=lt[-1]:
   j=np.searchsorted(lt,t);j=min(j,len(lt)-1)
   if j and max(int(lt[j])-t,t-int(lt[j-1]))<=200000000:
    f=(t-int(lt[j-1]))/(int(lt[j])-int(lt[j-1]));vals.append((t,lla,lp[j-1]*(1-f)+lp[j]*f,sig,d['fix_type']))
 assert len(vals)>20
 ts=np.array([v[0] for v in vals],np.int64);tt=(ts-ts[0])*1e-9;x=np.array([v[2] for v in vals]);y=enu(np.array([v[1] for v in vals]));sg=np.array([v[3] for v in vals]);code=np.array([-1 if v[4] is None else v[4] for v in vals])
 report=dict(stage='completed',dataset=ds,sequence=seq,reference_used=False,heading_observation_used=False,zero_lever_assumption=True,formal_accuracy=False,promotion=False,n=len(vals),reported_sigma_median=np.median(sg,axis=0).tolist(),identical_consecutive_positions=int(np.sum(np.linalg.norm(np.diff(y,axis=0),axis=1)<1e-6)),windows={})
 for label,good in [('all',np.ones(len(ts),bool)),('cov_le_3m',(sg[:,:2].max(1)<=3)&(sg[:,2]<=5)),('fixed_cov_le_1m',(code==6)&(sg[:,:2].max(1)<=1)&(sg[:,2]<=5))]:
  windows=[]
  for start in range(0,int(tt[-1])+1,30):
   use=good&(tt>=start)&(tt<start+30);ids=np.flatnonzero(use)
   if len(ids)<10:continue
   a=x[ids];b=y[ids];span=float(np.max(np.linalg.norm(a[:,:2]-a[0,:2],axis=1)))
   if span<5:continue
   A,t,yaw=fit(a,b);e=a@A.T+t-b;later=good&(tt>=start+30)&(tt<start+90)
   windows.append(dict(start_s=start,n=len(ids),lio_span_m=span,yaw_deg=yaw,fit=metric(e),next_60s=metric(x[later]@A.T+t-y[later]) if later.sum()>=10 else None))
  report['windows'][label]=windows
 if not mag:report['raw_graph_ledger']=ledger(raw)
 else:report['raw_graph_ledger']=dict(R.read(raw/'arm/report.json')['factor_ledger'])
 R.write(out/'report.json',report);print(json.dumps(report,allow_nan=False),flush=True)
if __name__=='__main__':run(*sys.argv[1:3],*map(Path,sys.argv[3:]))
