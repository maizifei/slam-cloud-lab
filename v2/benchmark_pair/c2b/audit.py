"""Independent evidence assertions for local-only, late registration, controlled recovery and frozen map."""
import argparse,csv,json,pathlib,sys,zipfile
import numpy as np
from scipy.spatial.transform import Rotation
HERE=pathlib.Path(__file__).resolve().parent
MAP=HERE.parents[1]/'map';sys.path.insert(0,str(MAP))
from p08_prepare import check_manifest,read,write,require
from c0b3c2_prepare import get,sha
from c0b3c2_eval import load
from p09a_eval import arrays,local_ref,steps,innovations
from p09a_policy import spec,expected
from c0b3c_reference import ref,stats
REQ=read(HERE/'request.json')
def local_audit(base,out):
    s=read(base/'sensor/live-receipt.json');require(all(k.startswith('sensor/') for k in check_manifest(base)['files']),'local source')
    d=out/'gnss';lines=(d/'native.log').read_text().splitlines()
    def rec(key):return [v.split(',') for v in lines if v.startswith(key+',')]
    q=rec('C0LIVE_RESULT');require(len(q)==1,'native result')
    ticks,nl,nm,np_,no,lastopt,boot,reg,ng,hist=map(int,q[0][2:])
    require(ticks==s['imu_count'] and nl==s['expected_native_lio_count'] and nm==reg==ng==0,'native no GNSS/map/registration')
    require(len(rec('C0LIVE_INIT'))==1 and 0<=boot-int(s['bootstrap_ns'])<=s['max_imu_tick_ns'],'single local bootstrap')
    require(rec('C0C1_GNSS_RESULT')==[['C0C1_GNSS_RESULT','0']] and not rec('P08_ENU_REGISTER') and not rec('C0LIVE_REJECT'),'zero global or rejected')
    dispatch=list(csv.DictReader((d/'dispatch.csv').open()));require(all(x['type']=='lio' for x in dispatch) and len(dispatch)==nl,'only LIO dispatch')
    require(sha(''.join(f"{x['source_ns']},{x['delivery_ns']}\n" for x in dispatch).encode())==s['expected_dispatch_sha256'],'exact native LIO dispatch')
    origin=int(s['origin_ns']);fac=rec('HF_DIAG_FACTOR');require(len(fac)==nl and all(x[1]=='LioAbsolute' and x[3]=='buffered' and abs(float(x[5]))<=.025000001 for x in fac),'actual native LIO factors only')
    require([origin+round((float(x[2])-1)*1e9) for x in fac]==[int(v['source_ns']) for v in dispatch],'exact LIO factor source')
    up=rec('HF_C0B_UPDATE');require(len(up)>20 and all(x[-1]=='1' for x in up),'native optimizer updates')
    a,o=load(d/'propagated.csv'),load(d/'optimized.csv');require(len(a)==np_ and len(o)==no and lastopt>next(reversed(a))-250000000,'local full-tail output')
    for f in ['enu_world.csv','registration.csv','gnss-input.csv','map-input.csv','recovery-policy.csv']:require(not list(csv.DictReader((d/f).open())),'zero '+f)
    tr=read(d/'transport.json');require(tr['output_roundtrip_exact'] and tr['no_gnss_or_map_endpoints'] and tr['imu_acked']==ticks and tr['lio_acked']==s['local_count'] and tr['global_samples']==0,'transport')
    t,p=arrays(a);lp,lq,_=local_ref(base,t,spec()['shadow']);st=steps(t,p,lp,lq,t[1],t[-1])
    write(out/'native-qualification.json',dict(native_audit_pass=True,no_gnss_no_map=True,lio_factors=nl,gnss_factors=0,map_factors=0,global_samples=0,imu_count=ticks,propagated=np_,optimized=no,continuity=st,transport=tr,promotion=False))
def comp(a,b,start,end):
    t=[n for n in a if start<=n<end];require(t==[n for n in b if start<=n<end] and len(t)>20,'identical complete prefix timeline')
    x=np.array([a[n] for n in t]);y=np.array([b[n] for n in t]);u=np.linalg.norm(x[:,:3]-y[:,:3],axis=1);ang=np.degrees((Rotation.from_quat(x[:,3:]).inv()*Rotation.from_quat(y[:,3:])).magnitude())
    return dict(n=len(t),position_rms_m=float(np.sqrt(np.mean(u*u))),angle_rms_deg=float(np.sqrt(np.mean(ang*ang))),max_position_m=float(u.max()))
def close(q):return q['position_rms_m']<=REQ['pre_factor_equivalence_position_rms_m'] and q['angle_rms_deg']<=REQ['pre_factor_equivalence_angle_rms_deg']
def recovery(base,track,start,end):
    r=spec();t,p=arrays(track);lp,lq,_=local_ref(base,t,r['shadow']);fixes,_=expected(base,'nominal')
    fixes=[x for x in fixes if start<=int(x['source_ns'])<=end]
    st=steps(t,p,lp,lq,start,end);iv=innovations(t,p,fixes,start,r['screens'],np.array(read(MAP/'a2c0c1-request.json')['antenna_in_imu_m']));g=r['screens']
    return dict(steps=st,innovation=iv,strict_screen_pass=st['max_step_m']<=g['recovery_max_step_m'] and st['max_motion_proxy_residual_m']<=g['recovery_max_nonphysical_step_m'] and iv['settle_s'] is not None and iv['settle_s']<=g['max_settle_s'] and iv['terminal_5s']['rmse_m']<=g['terminal_antenna_innovation_rmse_m'])
def run(a):
    a.out.mkdir(parents=True,exist_ok=True);a.cache.mkdir(parents=True,exist_ok=True)
    for key in ('prior_gnss','prior_light','prior_map_comparison'):
        dest=a.cache/key;dest.mkdir(exist_ok=True)
        with zipfile.ZipFile(get(REQ[key],a.cache)) as z:z.extractall(dest)
    prev=a.cache/'prior_gnss';old=read(a.cache/'prior_map_comparison/qualification.json')
    require(old['comparison_qualified'] and old['native']['gnss']==read(prev/'native-qualification.json'),'prior graph evidence')
    loc=load(a.local/'gnss/propagated.csv');baseline=load(prev/'gnss/propagated.csv')
    orig=read(a.base/'motion-init.json');reg=int(orig['delivery_ns']);start=int(read(a.base/'sensor/live-receipt.json')['origin_ns'])
    qloc=read(a.local/'native-qualification.json');require(qloc['native_audit_pass'],'local gate')
    results={'local_only':dict(qualification=qloc,pre_gnss_equivalence=comp(loc,baseline,start,reg))}
    for mode in ('late','drop'):
        root=getattr(a,mode);base=getattr(a,mode+'_base');q=read(root/'native-qualification.json');require(q['native_audit_pass'] and q['native_policy_audit_pass'] and q['map_factors']==0,'native '+mode)
        l=load(root/'gnss/propagated.csv');g=load(root/'gnss/enu_world.csv');motion=read(base/'motion-init.json');nr=int(motion['delivery_ns']);require(list(g)[0]==nr and list(l)[0]<nr and len(l)>len(g),'no global backfill')
        if mode=='late':
            results[mode]=dict(qualification=q,local_prefix_equivalence=comp(l,loc,start,nr),registration_s=(nr-start)/1e9,local_pre_registration_samples=sum(n<nr for n in l),origin_first_retained=True)
        else:
            lo,hi=[start+k*10**9 for k in REQ['controlled_dropout_s']]
            dispatch=list(csv.DictReader((root/'gnss/gnss-input.csv').open()));require(not any(lo<=int(x['source_ns'])<hi for x in dispatch) and any(int(x['source_ns'])>=hi for x in dispatch),'controlled no factors and post-gap recovery')
            gn=read(base/'gnss-all.json');rr=next(int(x['source_ns']) for x in gn['rows'] if int(x['source_ns'])>=hi)
            results[mode]=dict(qualification=q,pre_drop_equivalence=comp(l,baseline,start,lo),recovery=recovery(base,g,rr,rr+15*10**9),continued_during_drop=sum(lo<=n<hi for n in g))
    light=read(a.light/'native-qualification.json');require(light['native_audit_pass'] and light['native_policy_audit_pass'] and light['map_factors']>0,'frozen map native regression')
    g=load(a.light/'light/enu_world.csv');bl=load(prev/'gnss/enu_world.csv')
    live=read(a.light/'light/live-receipt.json');first=int(live['delivered'][0][1]);preeq=comp(g,bl,reg,first)
    prior=read(MAP/'a2c0b3c-reference-request.json');sys.path.insert(0,str(a.official/'eval'));from coords import enu_to_latlon,latlon_to_utm
    c,cts,gt=ref(a.official/'ground_truth/construction_seq2.csv',prior['seq2_csv_sha256']);t,p=arrays(g);origin=read(a.base/'gnss-all.json')['origin'];lever=np.array(prior['base_center_in_imu_m']);est=[]
    for u in cts:
        k=int(np.argmin(abs(t-u)));require(abs(t[k]-u)<=prior['max_timestamp_association_ns'],'survey association');v=p[k];est.append(latlon_to_utm(*enu_to_latlon(v[:3]+Rotation.from_quat(v[3:]).apply(lever),*origin)))
    require(len(est)==16 and t[0]<=cts[0] and t[-1]>=cts[-1],'all 16 controls');horiz=stats(np.asarray(est)-gt-[0,0,48.22])['horizontal_rmse_m'];old_h=old['groups']['48.22']['all']['light']['horizontal_rmse_m']
    results['map']=dict(qualification=light,pre_map_equivalence=preeq,horizontal_rmse_m=horiz,prior_horizontal_rmse_m=old_h,margin_m=REQ['map_regression_horizontal_margin_m'],horizontal_screen_pass=horiz<=old_h+REQ['map_regression_horizontal_margin_m'],recovery=recovery(a.base,g,int(read(a.base/'gnss-all.json')['outage_ns'][1]),int(read(a.base/'gnss-all.json')['outage_ns'][1])+15*10**9))
    structural=all(close(x) for x in (results['local_only']['pre_gnss_equivalence'],results['late']['local_prefix_equivalence'],results['drop']['pre_drop_equivalence'],preeq))
    quality=results['drop']['recovery']['strict_screen_pass'] and results['map']['horizontal_screen_pass'] and results['map']['recovery']['strict_screen_pass']
    q=dict(experiment_id=REQ['experiment_id'],functional_gate=structural,quality_screen_pass=quality,representative_sequence='RTK-SLAM Construction Seq2',all_dataset_controlled_outage_qualified=False,production_qualified=False,promotion=False,results=results)
    jump=read(a.out/'jumps/jump-audit.json');q['c2a_jump_review']={k:{f:v[f] for f in ('paired_adjacent_steps','max_raw_step_m','max_residual_m','residual_p99_m')} for k,v in jump['results'].items()};require(set(q['c2a_jump_review'])=={'rtk-slam','msn-de','i2nav-robot'},'three C2A jump audits')
    write(a.out/'summary.json',q);print('C2B structural',structural,'quality',quality,flush=True)
    require(structural,'pre-factor equivalence regression')
if __name__=='__main__':
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='cmd',required=True);x=s.add_parser('local');x.add_argument('--base',type=pathlib.Path,required=True);x.add_argument('--out',type=pathlib.Path,required=True)
    x=s.add_parser('aggregate')
    for k in ('base','late-base','drop-base','local','late','drop','light','official','cache','out'):x.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();local_audit(a.base,a.out) if a.cmd=='local' else run(a)
