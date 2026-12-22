"""Independent reference for native recovery scheduler; quality/gap based, no query fit."""
import argparse,csv,json,math,pathlib,subprocess
from p08_prepare import read,write,check_manifest,require
HERE=pathlib.Path(__file__).resolve().parent
def spec():return read(HERE/'p09a-request.json')
def decisions(rows,profile):
    cfg=spec();p=cfg['profiles'][profile];last=streak=begin=0;acquire=ramp=False
    out=[]
    for e in rows:
        t=int(e['source_ns']);require(t>last and e['status']==4,'ordered qualified observations');dt=t-last if last else 0;last=t
        if p['confirm']==1:accept,scale,phase,streak=True,1.,'nominal',0
        else:
            if dt>cfg['gap_ns'] or ((acquire or ramp) and dt>cfg['max_confirm_gap_ns']):acquire=True;ramp=False;streak=0
            if acquire:
                streak+=1
                if streak<p['confirm']:
                    out.append(dict(source_ns=str(t),delivery_ns=e['delivery_ns'],accepted=False,scale=p['initial_scale'],phase='confirm',streak=streak));continue
                acquire=False;ramp=True;begin=t
            if ramp and (t-begin)*1e-9>=p['ramp_s']:ramp=False;streak=0
            phase='ramp' if ramp else 'normal';scale=math.exp(math.log(p['initial_scale'])*(1-(t-begin)*1e-9/p['ramp_s'])) if ramp else 1.;accept=True
        out.append(dict(source_ns=str(t),delivery_ns=e['delivery_ns'],accepted=accept,scale=scale,phase=phase,streak=streak))
    return out
def expected(base,profile):
    d=read(base/'gnss-all.json');reg=int(read(base/'motion-init.json')['delivery_ns']);rows=[x for x in d['rows'] if int(x['source_ns'])>reg];return rows,decisions(rows,profile)
def test_native(exe,rows,profile):
    cfg=spec();p=cfg['profiles'][profile];ds=decisions(rows,profile)
    out=subprocess.check_output([str(exe),str(cfg['gap_ns']),str(cfg['max_confirm_gap_ns']),str(p['confirm']),str(p['initial_scale']),str(p['ramp_s'])],input='\n'.join(x['source_ns'] for x in rows)+'\n',text=True)
    actual=list(csv.reader(out.splitlines()));require(len(actual)==len(ds),'native policy length')
    for a,d in zip(actual,ds):require(a[0]==d['source_ns'] and int(a[1])==int(d['accepted']) and abs(float(a[2])-d['scale'])<1e-10 and a[3]==d['phase'] and int(a[4])==d['streak'],'Python and C++ decisions identical')
    return ds
def preflight(base,exe):
    check_manifest(base);r=spec();q={}
    for name in r['profiles']:
        rows,_=expected(base,name);d=test_native(exe,rows,name);ramp=[x for x in d if x['phase']=='ramp'];reject=[x for x in d if not x['accepted']]
        q[name]=dict(input=len(d),accepted=sum(x['accepted'] for x in d),held=len(reject),ramp_count=len(ramp),first_ramp=ramp[0] if ramp else None,last_ramp=ramp[-1] if ramp else None,first_held=reject[0] if reject else None)
        if name!='nominal':require(len(reject)==2 and ramp and abs(ramp[0]['scale']-r['profiles'][name]['initial_scale'])<1e-10 and ramp[-1]['scale']>=1,'expected actual recovery state')
    # Negative / restarted streak / short gap / repeated gap, no dependence on known outage endpoints.
    for profile in r['profiles']:
        seq=[1_000_000_000,1_100_000_000,2_100_000_001,2_200_000_001,2_600_000_001,2_700_000_001,2_800_000_001,2_900_000_001,4_500_000_001,4_600_000_001,4_700_000_001,4_800_000_001]
        rows=[dict(source_ns=str(t),delivery_ns=str(t+50000000),status=4) for t in seq];test_native(exe,rows,profile)
    return dict(profiles=q,native_reference_match=True,restart_unit_case_pass=True,truth_read=False,promotion=False)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--base',type=pathlib.Path,required=True);p.add_argument('--exe',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);a=p.parse_args();q=preflight(a.base,a.exe);write(a.out,q);print(json.dumps(q),flush=True)
