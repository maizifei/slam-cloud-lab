"""Audit native position factors, exact source timestamps, fixed gauge and DDS roundtrip."""
import argparse,csv,json,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
from c0b3c2_eval import load
from c0a_prepare import read,write,digest,require
HERE=pathlib.Path(__file__).resolve().parent
def run(inp,p,arm):
    d=p/arm;spec=read(HERE/'a2c0c1-request.json');r=read(HERE/'a2c0b3c2-request.json');s=read(inp/'sensor/live-receipt.json');m=read(inp/'map-replay.json');geo=read(inp/'georef.json');origin=int(s['origin_ns']);boot=int(s['bootstrap_ns']);reg=int(m['registration']['source_ns']);joint=arm=='joint'
    fixes=read(inp/'gnss.json')['rows'] if joint else [];maps=m['maps']
    def absns(v):return origin+round((float(v)-1)*1e9)
    lines=(d/'native.log').read_text().splitlines()
    def rec(tag):return [l.split(',') for l in lines if l.startswith(tag+',')]
    result=rec('C0LIVE_RESULT');require(len(result)==1,'native result')
    ticks,nl,nm,np_,no,lastopt,init,registered,ng,history=map(int,result[0][2:])
    require(ticks==s['imu_count'] and nl==s['expected_native_lio_count'] and nm==len(maps)==547 and registered==reg and 0<=init-boot<=s['max_imu_tick_ns'],'native expected counts')
    require(len(rec('C0LIVE_INIT'))==len(rec('C0LIVE_REGISTER'))==1 and rec('C0C1_GNSS_RESULT')==[['C0C1_GNSS_RESULT',str(len(fixes))]],'single initialization, GNSS ack count')
    require(not rec('C0LIVE_REJECT'),'no unexpected rejection')
    native=list(csv.DictReader((d/'dispatch.csv').open()))
    lio=[x for x in native if x['type']=='lio'];mp=[x for x in native if x['type']=='map'];gn=[x for x in native if x['type']=='gnss']
    require(digest(''.join(f"{x['source_ns']},{x['delivery_ns']}\n" for x in lio).encode())==s['expected_dispatch_sha256'],'exact LIO dispatch')
    def pairs(rows):return [[e['source_ns'],e['delivery_ns']] for e in rows]
    require(pairs(mp)==pairs(maps) and pairs(gn)==pairs(fixes) and read(d/'delivery-receipt.json')==dict(map=pairs(mp),gnss=pairs(gn)),'exact actual map and scheduled GNSS dispatch')
    factors=rec('HF_DIAG_FACTOR')
    def assoc(name,rows):
        f=[x for x in factors if x[1]==name]
        require([absns(x[2]) for x in f]==[int(x['source_ns']) for x in rows] and all(x[3]=='buffered' and abs(float(x[5]))<=r['max_association_s']+1e-9 for x in f),name+' factor actual matched/association')
        return max((abs(float(x[5])) for x in f),default=0.)
    lmax=assoc('LioAbsolute',lio);mmax=assoc('MapAbsolute',mp);gmax=assoc('GNSS_fixed',gn)
    mf=rec('HF_C0B_MAP');require(len(mf)==nm and [absns(x[2]) for x in mf]==[int(x['source_ns']) for x in mp] and all(x[1]=='buffered' and x[4:]==['1','1'] for x in mf),'MapAbsolute single fixed X(k)')
    a=load(d/'propagated.csv');o=load(d/'optimized.csv');b=load(d/'map_world.csv');g=load(d/'registration.csv')
    require(len(a)==np_ and len(o)==no and len(b)==ng and list(g)==[reg] and list(b)==[n for n in a if n>=reg],'no retrospective global output')
    P=g[reg];require(np.allclose(P,m['registration']['map_odom'],atol=1e-10,rtol=0),'same recorded map/HF gauge')
    T=np.array(geo['T_enu_map']);E_R_H=T[:3,:3]@Rotation.from_quat(P[3:]).as_matrix();E_p_H=T[:3,:3]@P[:3]+T[:3,3]
    rr=list(csv.DictReader((d/'gnss-input.csv').open()));require(len(rr)==len(fixes)==len(gn),'native GNSS position receipt')
    for x,y in zip(rr,fixes):
        require(x['source_ns']==y['source_ns'] and x['delivery_ns']==y['delivery_ns'],'native GNSS time')
        e=np.array([float(x['enu_'+k]) for k in 'xyz']);h=np.array([float(x['hf_'+k]) for k in 'xyz'])
        require(np.max(abs(e-y['position_m']))<1e-10 and np.max(abs(h-E_R_H.T@(e-E_p_H)))<1e-8,'native ENU->HF antenna transform')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up) and lastopt>next(reversed(a))-250000000,'optimizer/tail')
    def seq(arr):return np.array(list(arr.values()))
    aa=seq(a);bb=seq(b);expected=seq({n:a[n] for n in b});rot=Rotation.from_quat(P[3:])
    require(float(np.max(np.linalg.norm(rot.apply(expected[:,:3])+P[:3]-bb[:,:3],axis=1)))<1e-8 and float(np.max((rot*Rotation.from_quat(expected[:,3:])*Rotation.from_quat(bb[:,3:]).inv()).magnitude()))<1e-6,'map output gauge')
    step=np.linalg.norm(np.diff(aa[:,:3],axis=0),axis=1);angle=(Rotation.from_quat(aa[:-1,3:]).inv()*Rotation.from_quat(aa[1:,3:])).magnitude()*180/np.pi
    tr=read(d/'transport.json');require(tr['output_roundtrip_exact'] and tr['imu_acked']==ticks and tr['lio_acked']==s['local_count'] and tr['map_acked']==nm and tr['gnss_acked']==len(fixes) and tr['propagated']==np_ and tr['optimized']==no and tr['global_samples']==ng,'DDS transport')
    q=dict(arm=arm,experiment_id=spec['experiment_id'],native_audit_pass=True,lio_factors=nl,map_factors=nm,gnss_factors=len(gn),updates=len(up),max_lio_association_s=lmax,max_map_association_s=mmax,max_gnss_association_s=gmax,max_imu_step_m=float(step.max()),p99_imu_step_m=float(np.percentile(step,99)),max_imu_step_deg=float(angle.max()),continuity_screen_pass=bool(step.max()<=r['max_imu_step_m'] and angle.max()<=r['max_imu_step_deg']),gnss_sigma_m=spec['gnss_sigma_m'] if joint else None,gnss_covariance_qualified=False,measured_map_replay=True,live_matcher=False,query_truth_read=False,promotion=False,transport=tr)
    write(p/'native-qualification.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--arm',choices=['clean','joint'],required=True);a=p.parse_args();run(a.fixture,a.out,a.arm)
