"""Audit exact native factor dispatch, fixed ENU gauge and map-free isolation."""
import argparse,csv,json,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_eval import load
from p08_prepare import read,write,sha,require,check_manifest,mat
from p09a_policy import decisions,spec as recovery_spec
from p09b2_feedback_audit import verify
HERE=pathlib.Path(__file__).resolve().parent
def run(base,mp,query,p,arm,profile):
    check_manifest(base);d=p/arm;s=read(base/'sensor/live-receipt.json');init=read(base/'motion-init.json');gns=read(base/'gnss-all.json');origin=int(s['origin_ns']);boot=int(s['bootstrap_ns']);reg=int(init['delivery_ns'])
    r=read(HERE/'a2c0b3c2-request.json');maps,live=verify(base,mp,query,d,arm,load(d/'enu_world.csv'));inputs=[x for x in gns['rows'] if int(x['source_ns'])>reg];expected_decisions=decisions(inputs,profile);fixes=[x for x,d in zip(inputs,expected_decisions) if d['accepted']];require((arm=='gnss')==(mp is None)==(query is None),'native map isolation')
    def absns(v):return origin+round((float(v)-1)*1e9)
    lines=(d/'native.log').read_text().splitlines()
    def rec(tag):return [l.split(',') for l in lines if l.startswith(tag+',')]
    result=rec('C0LIVE_RESULT');require(len(result)==1,'native result')
    ticks,nl,nm,np_,no,lastopt,boot_actual,registered,ng,history=map(int,result[0][2:])
    require(ticks==s['imu_count'] and nl==s['expected_native_lio_count'] and nm==len(maps) and registered==reg and 0<=boot_actual-boot<=s['max_imu_tick_ns'],'native source counts')
    require(len(rec('C0LIVE_INIT'))==len(rec('P08_ENU_REGISTER'))==1 and rec('C0C1_GNSS_RESULT')==[['C0C1_GNSS_RESULT',str(len(fixes))]],'single local/ENU registration')
    require(not rec('C0LIVE_REJECT'),'no unexpected rejection')
    native=list(csv.DictReader((d/'dispatch.csv').open()));lio=[x for x in native if x['type']=='lio'];mpd=[x for x in native if x['type']=='map'];gn=[x for x in native if x['type']=='gnss']
    require(sha(''.join(f"{x['source_ns']},{x['delivery_ns']}\n" for x in lio).encode())==s['expected_dispatch_sha256'],'exact LIO dispatch')
    def pairs(rows):return [[e['source_ns'],e['delivery_ns']] for e in rows]
    require(pairs(mpd)==pairs(maps) and pairs(gn)==pairs(fixes) and read(d/'delivery-receipt.json')==dict(map=pairs(mpd),gnss=pairs(inputs)),'exact actual map and GNSS dispatch')
    factors=rec('HF_DIAG_FACTOR')
    def assoc(name,rows):
        f=[x for x in factors if x[1]==name];require([absns(x[2]) for x in f]==[int(x['source_ns']) for x in rows] and all(x[3]=='buffered' and abs(float(x[5]))<=r['max_association_s']+1e-9 for x in f),name+' factor actual association')
        return max((abs(float(x[5])) for x in f),default=0.)
    lmax=assoc('LioAbsolute',lio);mmax=assoc('MapAbsolute',mpd);gmax=assoc('GNSS_fixed',gn)
    mf=rec('HF_C0B_MAP');require(len(mf)==nm and all(x[1]=='buffered' and x[4:]==['1','1'] for x in mf) and [absns(x[2]) for x in mf]==[int(x['source_ns']) for x in mpd],'single fixed X(k) map factors')
    a=load(d/'propagated.csv');o=load(d/'optimized.csv');b=load(d/'enu_world.csv');g=load(d/'registration.csv')
    require(len(a)==np_ and len(o)==no and len(b)==ng and list(g)==[reg] and list(b)==[n for n in a if n>=reg],'no retrospective ENU output')
    require(np.allclose(g[reg],init['enu_hf'],atol=1e-10,rtol=0),'same independent ENU gauge')
    T=mat(g[reg]);rr=list(csv.DictReader((d/'gnss-input.csv').open()));require(len(rr)==len(fixes)==len(gn),'GNSS receipt')
    for x,y in zip(rr,fixes):
        require(x['source_ns']==y['source_ns'] and x['delivery_ns']==y['delivery_ns'],'GNSS time')
        e=np.array([float(x['enu_'+k]) for k in 'xyz']);h=np.array([float(x['hf_'+k]) for k in 'xyz'])
        require(np.max(abs(e-y['position_m']))<1e-10 and np.max(abs(h-T[:3,:3].T@(e-T[:3,3])))<1e-8,'ENU-to-HF antenna transform')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up) and lastopt>next(reversed(a))-250000000,'optimizer/tail')
    def seq(arr):return np.array(list(arr.values()))
    aa=seq(a);bb=seq(b);expected=seq({n:a[n] for n in b});rot=Rotation.from_quat(g[reg][3:])
    require(np.max(np.linalg.norm(rot.apply(expected[:,:3])+g[reg][:3]-bb[:,:3],axis=1))<1e-8 and np.max((rot*Rotation.from_quat(expected[:,3:])*Rotation.from_quat(bb[:,3:]).inv()).magnitude())<1e-6,'ENU output gauge')
    step=np.linalg.norm(np.diff(aa[:,:3],axis=0),axis=1);angle=(Rotation.from_quat(aa[:-1,3:]).inv()*Rotation.from_quat(aa[1:,3:])).magnitude()*180/np.pi
    tr=read(d/'transport.json');require(tr['output_roundtrip_exact'] and tr['causal_motion_certificate_recomputed'] and tr['imu_acked']==ticks and tr['lio_acked']==s['local_count'] and tr['map_acked']==nm and tr['gnss_acked']==len(inputs) and tr['gnss_accepted']==len(fixes) and tr['propagated']==np_ and tr['optimized']==no and tr['global_samples']==ng,'DDS transport')
    policy_rows=list(csv.DictReader((d/'recovery-policy.csv').open()));require(len(policy_rows)==len(inputs),'complete native policy trace')
    sigma=np.array(read(HERE/'p08-request.json')['gnss_sigma_m'])
    for a0,b0 in zip(policy_rows,expected_decisions):
        require(a0['source_ns']==b0['source_ns'] and a0['delivery_ns']==b0['delivery_ns'] and int(a0['accepted'])==int(b0['accepted']) and a0['phase']==b0['phase'] and int(a0['streak'])==b0['streak'] and abs(float(a0['scale'])-b0['scale'])<1e-10,'native scheduler actual decision')
        require(np.max(abs(np.array([float(a0['sigma_'+k]) for k in 'xyz'])-sigma*b0['scale']))<1e-10,'actual native sigma')
    lock=read(d/'consumer-config.json');require((arm=='gnss')==(mp is None) and bool(lock['map_enabled'])==(mp is not None) and (mp is not None or 'enu_map' not in lock),'map-free native config')
    q=dict(experiment_id='V2-P1-09-B2-LIVE-FEEDBACK',arm=arm,profile=profile,native_policy_audit_pass=True,gnss_received=len(inputs),gnss_held=len(inputs)-len(fixes),native_audit_pass=True,lio_factors=nl,map_factors=nm,gnss_factors=len(gn),updates=len(up),max_lio_association_s=lmax,max_map_association_s=mmax,max_gnss_association_s=gmax,enu_registration_ns=str(reg),max_imu_step_m=float(step.max()),p99_imu_step_m=float(np.percentile(step,99)),max_imu_step_deg=float(angle.max()),continuity_screen_pass=bool(step.max()<=r['max_imu_step_m'] and angle.max()<=r['max_imu_step_deg']),no_map=mp is None,gnss_covariance_qualified=False,map_covariance_qualified=False,live_matcher=bool(mp),feedback=live,query_truth_read=False,promotion=False,transport=tr)
    write(p/'native-qualification.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('base','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    p.add_argument('--map',type=pathlib.Path);p.add_argument('--query',type=pathlib.Path);p.add_argument('--arm',choices=['gnss','full','light'],required=True);p.add_argument('--profile',choices=['nominal','ramp3','ramp8'],required=True);a=p.parse_args();run(a.base,a.map,a.query,a.out,a.arm,a.profile)
