"""Separate A/B experiment integrity from historical parity and deployment."""
import collections,csv,importlib.util,json,math,os,sys
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent;U=H.parent;E=Path('evidence');N=E/'i2nav-b2'
def read(p):return json.loads(Path(p).read_text())
def rows(p):
 with Path(p).open() as f:return list(csv.DictReader(f))
def module(name,path):
 spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def main():
 pol=os.environ['Q2_POLICY'];r=read(E/'p2c2-report.json');s=read(N/'adapter_summary.json');seq=os.environ['SEQUENCE'];assert seq=='parking00'
 a=read(E/'candidate-build/runtime-binaries.json');b=read(E/'candidate-after-replay/runtime-binaries.json')
 assert a==b==read(N/'runtime-binaries.json') and a['executables']==read(U/'P2_DEVELOPMENT_FREEZE.json')['executables']
 cfg=yaml.safe_load((N/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
 assert cfg['gnss_covariance_policy']==pol and float(cfg.get('factor_delay_s',0.))==0.
 assert all(v for k,v in r['checks'].items() if k not in ('historical_rmse','no_lio_submission_loss_and_admission_accounted'))
 assert r['association']['association_pass'] and all(x['exact'] for x in r['callback_receipts'].values())
 assert read(E/'p2e-startup.json')['pass_startup'];g=read(N/'paused_start_gate.json');assert g['ready'] and g['initially_paused'] and g['resumed'] and g['pre_resume_trace_empty'] and not any(g['pre_resume_monitor_counts'].values()) and g['stable_seconds']>=4
 old=read(U/'p2e_b1_r1/prior-lock.json')['cases'][seq];assert s['lio_received']==old['summary']['lio_received'] and s['lio_submitted']==old['summary']['lio_submitted'] and s['gnss_seen']==old['summary']['gnss_seen']
 life=module('life',U/'p2e_b1_r1/audit.py');fut=module('fut',U/'p2e_b1_r4/audit.py')
 recv={int(x)/1e9 for x in (N/'gnss_received_ns.txt').read_text().splitlines()}
 l=life.check_trace([dict(event=x['event'],**{k:float(x[k]) for k in ('epoch','oldest','lo','hi')}) for x in rows(N/'gnss_admission_lifecycle.csv')],s,float((N/'hf_local.tum').open().readline().split()[0]),recv,old)
 matched=set(l.pop('matched_epochs'));raw=collections.Counter();gnss=[]
 for line in (N/'hf.log').open(errors='replace'):
  if line.startswith('HF_E2BR_ASSOC,LioAbsolute,'):
   x=line.strip().split(',');assert len(x)==7
   if x[-1]=='1':raw[float(x[2])]+=1
  if 'HF_E2BR_ASSOC,OEM7_position,' in line:gnss.append(float(line.split('HF_E2BR_ASSOC,OEM7_position,',1)[1].split(',')[0]))
 assert len(gnss)==len(set(gnss))==s['gnss_submitted'] and set(gnss)<=matched and sum(raw.values())==s['lio_submitted']
 future=fut.close(rows(N/'future_lio_gate.csv'),raw)
 q={float(x['timestamp']):x for x in rows(N/'gnss_quality.csv') if x['reason']!='lio_unavailable'}
 c=rows(N/'gnss_covariance_selection.csv');opt={(float(x['timestamp']),float(x['report_timestamp'])) for x in rows(N/'optimized_state.csv')}
 assert len(c)==len(q)==len({float(x['timestamp']) for x in c}) and c
 which='legacy' if pol=='legacy_trace' else 'causal';sig=lambda x,k:tuple(x[k+'_'+v] for v in ('state','reason','accept'))
 used=future_latest=alternatives=0
 for x in c:
  t,pt,st,rt=map(float,(x['timestamp'],x['process_t'],x['causal_state_t'],x['causal_report_t']));z=q[t]
  assert x['policy']==pol and pt>=t and sig(x,'actual')==sig(x,which)==(z['state'],z['reason'],z['accepted'])
  assert math.isclose(float(x[which+'_nis']),float(z['nis_proxy']),rel_tol=1e-9,abs_tol=1e-9) and x[which+'_used']==z['cov_valid']
  if st>=0:assert st<=rt<=t and t-st<=2.000001 and (st,rt) in opt
  else:assert rt==-1 and x['causal_used']=='0'
  used+=x['causal_used']=='1';future_latest+=float(x['legacy_state_t'])>t;alternatives+=sig(x,'legacy')!=sig(x,'causal')
 # Original input verification, still against immutable normalized CDR.
 helper=module('input_audit',U/'p2e_b/audit.py').helpers()
 assert helper.i2input.verify(Path.cwd(),seq,os.environ['CASE_ROUTE'],read(E/'input-before.json'))
 sys.path.insert(0,str(U/'p3q'));from diagnose import one
 continuity=one(N,seq,1)
 z=dict(continuity=continuity,stage='P3-Q2',policy=pol,integrity_pass=True,original_checks=r['checks'],metrics=r['historical_accuracy'],paired_accuracy=r['paired_accuracy'],factor_counts=r['association']['counts'],lifecycle=l,future_lio=future,covariance_rows=len(c),causal_used=used,latest_future_count=future_latest,shadow_decision_differences=alternatives,production_admission=False,promotion=False)
 (E/'p3q2-report.json').write_text(json.dumps(z,indent=2,allow_nan=False)+'\n');print(json.dumps(z,indent=2))
if __name__=='__main__':main()
