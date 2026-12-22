"""Read-only paired evaluation. A missing comparable reference is a capability block, never a zero error."""
import argparse, csv, hashlib, io, json, os, pathlib, sys, zipfile
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
HERE=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'map'))
from c0b3c2_prepare import get,require,write
from c0b3c_reference import ref
from p08_prepare import mat

REQUEST=json.loads((HERE/'request.json').read_text())

def j(z,path):return json.loads(z.read(path))
def rows(z,path):return list(csv.DictReader(io.StringIO(z.read(path).decode())))
def parse_ns(v):
    from decimal import Decimal
    return int(Decimal(v)*10**9)
def validate_time(t):
    require(len(t)>1 and np.all(np.diff(t)>0),'nonempty strictly increasing timestamps')
def stats(e):
    e=np.asarray(e,float);require(e.ndim==2 and e.shape[1]==3 and len(e)>0 and np.isfinite(e).all(),'valid error dimensions')
    n=np.linalg.norm(e,axis=1)
    return dict(n=len(e),rmse_3d_m=float(np.sqrt(np.mean(n*n))),rmse_horizontal_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),rmse_vertical_m=float(np.sqrt(np.mean(e[:,2]**2))),rmse_xyz_m=np.sqrt(np.mean(e**2,axis=0)).tolist(),p95_3d_m=float(np.percentile(n,95)),max_3d_m=float(n.max()),end_3d_m=float(n[-1]))
def pair(l,h,g):
    s={'lio':stats(l-g),'hf':stats(h-g)}
    for k in ('3d','horizontal','vertical'):
        a=s['lio'][f'rmse_{k}_m'];b=s['hf'][f'rmse_{k}_m']
        s[f'hf_reduction_{k}_pct']=100*(a-b)/a if a>1e-10 else None
    return s
def nearest(t,u):
    i=int(np.searchsorted(t,u));return min((x for x in (i-1,i) if 0<=x<len(t)),key=lambda x:abs(int(t[x])-int(u)))
def interp(t,p,u,max_ns):
    k=int(np.searchsorted(t,u))
    if k<len(t) and t[k]==u:return p[k],0
    require(0<k<len(t),'bracketed reference epoch')
    gap=max(u-int(t[k-1]),int(t[k])-u)
    require(gap<=max_ns,'paired interpolation bracket tolerance')
    f=(u-int(t[k-1]))/int(t[k]-t[k-1])
    return np.r_[(1-f)*p[k-1,:3]+f*p[k,:3],Slerp([0.,1.],Rotation.from_quat(p[k-1:k+1,3:]))([f]).as_quat()[0]],gap
def rpe(t,l,h,g,lag,tol):
    # Endpoint translation difference in the common axes, not SE(3) rotation RPE.
    idx=[];dst=[]
    for i,u in enumerate(t):
        aim=int(u+lag*1e9)
        if aim>t[-1]:break
        k=nearest(t,aim)
        if k>i and abs(int(t[k])-aim)<=tol*1e9:idx.append(i);dst.append(k)
    if not idx:return None
    return pair(l[dst]-l[idx],h[dst]-h[idx],g[dst]-g[idx])
def verified_manifest(z):
    m=j(z,'manifest.json')
    for p,s in m['files'].items():require(hashlib.sha256(z.read(p)).hexdigest()==s,'base member digest '+p)
    require(m['no_map'] and not m['query_truth_read'],'map/truth isolation')
    return m

def rtk(cfg,cache,official,out):
    prior=json.loads((HERE.parent/'map/a2c0b3c-reference-request.json').read_text())
    sys.path.insert(0,str(official/'eval'))
    from coords import enu_to_latlon,latlon_to_utm
    with zipfile.ZipFile(get(cfg['base'],cache)) as base, zipfile.ZipFile(get(cfg['native'],cache)) as hf, zipfile.ZipFile(get(cfg['prior_pair'],cache)) as previous:
        m=verified_manifest(base);require(m==j(hf,'base-manifest.json'),'native consumed exact LIO source')
        init=j(base,'motion-init.json');require(init==j(hf,'motion-init.json') and not init['query_truth_read'],'causal startup transform identity')
        q=j(hf,'native-qualification.json');require(q['native_audit_pass'] and q['native_policy_audit_pass'] and q['map_factors']==0 and q['gnss_factors']>0,'native GNSS-only factor audit')
        gn=j(base,'gnss-all.json');s0,s1=map(int,gn['outage_ns'])
        a=[x.split() for x in base.read('sensor/local.txt').decode().splitlines()]
        lt=np.array([int(x[0]) for x in a],dtype=np.int64);lp=np.array([list(map(float,x[1:])) for x in a])
        b=rows(hf,'gnss/enu_world.csv');ht=np.array([int(x['stamp_ns']) for x in b],dtype=np.int64);hp=np.array([[float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')] for x in b])
        validate_time(lt);validate_time(ht)
        require(int(init['delivery_ns'])==ht[0],'HF registration source')
        # The GNSS startup transform was originally fitted directly to native local LIO positions.
        T=mat(init['enu_hf']);lever=np.array(prior['base_center_in_imu_m'])
        c,ct,g=ref(official/'ground_truth/construction_seq2.csv',prior['seq2_csv_sha256'])
        old=j(previous,'qualification.json')
        require(len(ct)==16 and all(u>=int(init['delivery_ns']) for u in ct),'post-startup physical control set')
        records=[]
        for x,u,truth in zip(c,ct,g):
            i,k=nearest(lt,u),nearest(ht,u)
            require(lt[0]<=u<=lt[-1] and ht[0]<=u<=ht[-1] and max(abs(int(lt[i])-u),abs(int(ht[k])-u))<=cfg['association_max_ns'],'paired common association')
            # Interpolation is evaluator-only at the identical control time; no algorithm feedback.
            v,lg=interp(lt,lp,u,cfg['association_max_ns']);w,hg=interp(ht,hp,u,cfg['association_max_ns'])
            def earth(p,local):
                b=p[:3]+Rotation.from_quat(p[3:]).apply(lever)
                if local:b=T[:3,:3]@b+T[:3,3]
                return np.array(latlon_to_utm(*enu_to_latlon(b,*gn['origin'])))
            ll,hh=earth(v,True),earth(w,False)
            old_h=earth(hp[k],False)
            records.append(dict(id=x['point_id'],stamp_ns=str(u),env=x['env'],phase='before_outage' if u<=s0 else 'outage' if u<s1 else 'after_recovery',lio_timestamp_offset_ms=(int(lt[i])-u)/1e6,hf_timestamp_offset_ms=(int(ht[k])-u)/1e6,lio_bracket_max_ms=lg/1e6,hf_bracket_max_ms=hg/1e6,truth=truth.tolist(),lio_ellipsoid=ll.tolist(),hf_ellipsoid=hh.tolist(),hf_nearest_ellipsoid=old_h.tolist()))
        l=np.array([r['lio_ellipsoid'] for r in records]);h=np.array([r['hf_ellipsoid'] for r in records]);g=np.array([r['truth'] for r in records]);groups={}
        for datum in cfg['heights_m']:
            gg=g+[0,0,datum];part={}
            masks={'all':np.ones(len(g),bool)}
            for key in ('phase','env'):
                for val in sorted({r[key] for r in records}):masks[val]=np.array([r[key]==val for r in records])
            for key,mask in masks.items():part[key]=pair(l[mask],h[mask],gg[mask])
            # Verify HF error reproduces prior independently audited evaluation exactly.
            old_h=np.array([r['hf_nearest_ellipsoid'] for r in records]);require(abs(stats(old_h-gg)['rmse_3d_m']-old['groups'][str(datum)]['all']['gnss']['rmse_m'])<1e-7,'prior nearest HF metric reproduction')
            groups[str(datum)]=part
        write(out/'controls.json',records)
        return dict(status='paired_evaluated',reference_independent=True,reference_scope='16 surveyed base-center checkpoints; no continuous truth; two unresolved height conventions',alignment='same frozen causal GNSS startup ENU transform on pure LIO; no subsequent GNSS or survey fit on LIO; HF native ENU',same_lio_source_verified=True,lio_samples=len(lt),hf_samples=len(ht),reference_count=len(ct),common_count=len(records),coverage=1.,association='linear position + quaternion SLERP at identical reference time; nearest historical HF metric cross-check',max_interpolation_bracket_ms={k:max(r[k+'_bracket_max_ms'] for r in records) for k in ('lio','hf')},max_nearest_offset_ms={k:max(abs(r[k+'_timestamp_offset_ms']) for r in records) for k in ('lio','hf')},gnss_factors=q['gnss_factors'],map_factors=q['map_factors'],outage_duration_s=(s1-s0)/1e9,metrics_by_height=groups,adjacent_survey_displacement=pair(np.diff(l,axis=0),np.diff(h,axis=0),np.diff(g,axis=0)),absolute_vertical_qualified=False,reference_no_full_sequence_fit=True)

def i2nav(cfg,cache,out):
    root='i2nav-b2/'
    with zipfile.ZipFile(get(cfg['native'],cache)) as z:
        q=j(z,root+'execution-receipt.json');a=j(z,root+'accuracy.json');evaluation=j(z,root+'evaluation.json')
        require(q['association_pass'] and q['replay_pass'] and q['evaluation_pass'] and q['heading_locked'] and evaluation['metrics']==a,'native source/evaluation receipt')
        r=rows(z,root+'comparison.csv')
        t=np.array([parse_ns(x['timestamp']) for x in r],dtype=np.int64);validate_time(t)
        def xyz(key):return np.array([[float(x[key+'_'+k]) for k in ('e','n','u')] for x in r])
        g,l,h,h_yaw=map(xyz,('truth','lio','hf','hf_yaw'))
        require(len(t)==a['common_samples'] and abs((t[-1]-t[0])/1e9-a['common_duration_s'])<1e-5,'common trajectory coverage')
        n=a['pure_lio_initial_20s_yaw']['fit_count']
        require(n==a['hf_initial_20s_yaw']['fit_count']==a['hf_initial_20s_translation_only']['fit_count'] and n==int(np.sum(t<=t[0]+cfg['startup_fit_s']*1e9)) and 0<n<len(t),'identical startup fit mask')
        primary=pair(l[n:],h_yaw[n:],g[n:]);causal=pair(l[n:],h[n:],g[n:])
        for k,mat0 in [('pure_lio_initial_20s_yaw',primary['lio']),('hf_initial_20s_yaw',primary['hf']),('hf_initial_20s_translation_only',causal['hf'])]:
            require(abs(mat0['rmse_3d_m']-a[k]['post_fit']['rmse_m'])<1e-6,'historical heldout score reproduction '+k)
        # Saved comparison timestamps and aligned XYZ only; do not claim raw-reference reassociation.
        dt=t[n:];rr={str(lag):rpe(dt,l[n:],h_yaw[n:],g[n:],lag,cfg['rpe_time_tolerance_s']) for lag in cfg['rpe_lags_s']}
        return dict(status='paired_evaluated',reference_independent=None,reference_scope=q['reference_scope'],alignment='historical identical initial 20s yaw+translation only, no scale; held-out primary. HF translation-only companion retains causal yaw',reference_materialization='source artifact comparison.csv, independently recomputed held-out metrics; underlying raw truth reconstruction not rerun',common_count=len(t),fit_count=n,heldout_count=len(t)-n,common_duration_s=(t[-1]-t[0])/1e9,primary=primary,causal_hf_companion=causal,translation_displacement_rpe=rr,quality_groups_historical_all_samples=j(z,root+'quality_accuracy.json'),whole_sequence_fit_diagnostic={'lio':a['pure_lio_global_yaw'],'hf':a['hf_global_yaw']},absolute_geodetic_qualified=False)

def msn(cfg,cache):
    with zipfile.ZipFile(get(cfg['native'],cache)) as z:
        root='evidence/native/';q=j(z,root+'execution-receipt.json');e=j(z,root+'evaluation.json');m=j(z,root+'data-evidence/bundle-manifest.json')
        require(q['replay_pass'] and q['evaluation_pass'] and q['association_pass'] and q['exact_callbacks'],'native receipt')
        require(root+'C00/lio_local.tum' in z.namelist() and root+'C00/hf_world_odom.tum' in z.namelist(),'two trajectories available')
        return dict(status='blocked_paired_reference_export',reference_independent=False,reference_scope=e['scope'],blocker='native archive contains both trajectories but not evaluator time-associated GroundTruth.TXT/RTK-derived antenna reference. No substitution with fused input GNSS pairs.',reference_sha256={k:v for k,v in m['files'].items() if k.startswith('reference/')},hf_only_historical=e,native_contract_key=q['contract_key'],next_action='export evaluator-only conditional reference and lever-arm/datum contract during frozen same-input replay; then compute identical held-out pair')

def main():
    p=argparse.ArgumentParser();p.add_argument('--case',choices=REQUEST['cases'],required=True);p.add_argument('--cache',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--official',type=pathlib.Path);a=p.parse_args()
    a.cache.mkdir(parents=True,exist_ok=True);a.out.mkdir(parents=True,exist_ok=True)
    cfg=REQUEST['cases'][a.case]
    q={'rtk-slam':lambda:rtk(cfg,a.cache,a.official,a.out),'i2nav-robot':lambda:i2nav(cfg,a.cache,a.out),'msn-de':lambda:msn(cfg,a.cache),'fpv2':lambda:dict(status='blocked_unqualified',blocker=cfg['blocked_reason'])}[a.case]()
    q.update(dataset=a.case,sequence=cfg['sequence'],experiment_id=REQUEST['experiment_id'],reference_type=cfg['reference_type'],artifact_locks={k:v for k,v in cfg.items() if isinstance(v,dict) and 'id' in v},native_rerun=False,algorithm_tuning=False,promotion=False)
    write(a.out/'result.json',q);print(a.case,q['status'],flush=True)
if __name__=='__main__':main()
