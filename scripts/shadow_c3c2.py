#!/usr/bin/env python3
"""Causal shadow replay of actual callback pairs; no feedback, no ground truth."""
import argparse,json,math
from pathlib import Path
import numpy as np
from compare_run11c3c2 import read_csv,rotation,fit_window

WINDOWS=(15,30,60)
BLOCK=5.
LIMITS={'min_pairs':60,'min_minor_rms_m':1.,'max_angle_disagreement_deg':.15,
        'max_pivot_height_disagreement_m':.05,'max_last_pair_age_s':.5,
        'min_validation_pairs':20,'validation_vs_frozen_ratio':.95,
        'validation_vs_causal_hf_ratio':1.05,'min_independent_test_blocks':3,
        'test_vs_causal_hf_ratio':.95}
def rpy(R):
    return np.array([np.arctan2(R[2,1],R[2,2]),np.arctan2(-R[2,0],np.hypot(R[2,1],R[2,2])),np.arctan2(R[1,0],R[0,0])])
def euler(r,p,y):
    c,s=np.cos,np.sin
    return np.array([[c(y),-s(y),0],[s(y),c(y),0],[0,0,1]])@np.array([[c(p),0,s(p)],[0,1,0],[-s(p),0,c(p)]])@np.array([[1,0,0],[0,c(r),-s(r)],[0,s(r),c(r)]])
def asof(al,t):
    av=[x for x in al if float(x['report_timestamp'])<t and float(x['timestamp'])<=t]
    if not av:return None
    x=av[-1]
    return rotation([float(x[k]) for k in ('qx','qy','qz','qw')]),np.array([float(x['t'+k]) for k in 'xyz']),float(x['report_timestamp'])
def usable(row,raw=False):
    return int(row['pair_valid']) and (int(row['normal_trusted']) or (raw and row['reason']=='raw')) and not int(row['probe'])
def eligible(rows,start,end,available,raw=False):
    return [x for x in rows if start<float(x['timestamp'])<=end and float(x['process_t'])<=available and usable(x,raw)]
def arrays(rows):
    return (np.array([[float(x['l'+k]) for k in 'xyz'] for x in rows]),
            np.array([[float(x['g'+k]) for k in 'xyz'] for x in rows]),
            np.array([float(x['raw_sz']) for x in rows]))
def joint_fit(rows,ref,balance):
    """Exact height row of Rz(yaw)Ry(pitch)Rx(roll), with common pivot.
    Hold HF yaw and horizontal translation; only roll, pitch, pivot Z estimated.
    """
    if len(rows)<10 or ref is None:return None
    p,g,sig=arrays(rows);R0,t0,_=ref;angles=rpy(R0);yaw=angles[2]
    pivot=p.mean(0);q=p-pivot
    x=np.array([angles[0],angles[1],(R0@pivot+t0)[2]])
    if balance:
        block=np.floor((np.array([float(r['timestamp']) for r in rows])-float(rows[0]['timestamp']))/BLOCK)
        _,inv,cnt=np.unique(block,return_inverse=True,return_counts=True)
        block_weight=1./cnt[inv];block_weight/=block_weight.mean()
    else:block_weight=np.ones(len(rows))
    def calc(x):
        r,p,z=x;sr,cr,sp,cp=np.sin(r),np.cos(r),np.sin(p),np.cos(p)
        row=np.array([-sp,cp*sr,cp*cr])
        J=np.column_stack((q@np.array([0,cp*cr,-cp*sr]),q@np.array([-cp,-sp*sr,-sp*cr]),np.ones(len(q))))
        e=g[:,2]-q@row-z
        robust=np.minimum(1.,1.345/np.maximum(np.abs(e/sig),1e-12))
        w=np.sqrt(robust*block_weight)/sig
        return J*w[:,None],e*w,e
    rank=0
    for _ in range(20):
        A,b,_=calc(x);dx,_,rank,_=np.linalg.lstsq(A,b,rcond=1e-10)
        if rank<3:return None
        x+=dx
        if np.linalg.norm(dx)<1e-9:break
    A,b,res=calc(x);H=A.T@A
    R=euler(x[0],x[1],yaw);t=t0.copy();t[2]=x[2]-(R@pivot)[2]
    eig=np.linalg.eigvalsh(q[:,:2].T@q[:,:2]/len(q))
    return {'rpy_deg':np.degrees([x[0],x[1],yaw]).tolist(),'R':R.tolist(),'t_m':t.tolist(),'pivot_lio_m':pivot.tolist(),
            'minor_rms_m':float(np.sqrt(max(0,eig[0]))),'rank':int(rank),'n':len(rows),
            'joint_info':H.tolist(),'formal_cov_proxy':np.linalg.pinv(H).tolist(),
            'fit_z_rms_m':float(np.sqrt(np.mean(res**2))),'first_t':float(rows[0]['timestamp']),'last_t':float(rows[-1]['timestamp'])}
def full_fit(rows,al,end,window):
    # Only supplied causal training rows; no hidden validation points.
    d=fit_window(rows,[x for x in al if float(x['report_timestamp'])<end and float(x['timestamp'])<=end],end,window)
    if not d['available'] or d['rank']!=6:return None
    R=euler(*np.radians(d['fitted_rpy_deg']))
    return {'rpy_deg':d['fitted_rpy_deg'],'R':R.tolist(),'t_m':d['fitted_t_m'],'pivot_lio_m':d['center_lio_m'],
            'minor_rms_m':float(np.sqrt(max(0,d['xy_scatter_eigen_m2'][0]))),'rank':d['rank'],'n':d['n'],
            'formal_cov_proxy':d['formal_cov_proxy'],'fit_z_rms_m':d['fit_z_rms_m'],'first_t':d['first_t'],'last_t':d['last_t']}
def err(candidate,rows):
    if not rows or candidate is None:return np.array([])
    p,g,_=arrays(rows)
    return g[:,2]-(p@np.array(candidate['R']).T+np.array(candidate['t_m']))[:,2]
def hf_errors(al,rows,freeze=None):
    out=[]
    for row in rows:
        r=freeze or asof(al,float(row['timestamp']))
        if r is None:return np.array([])
        R,t,_=r;p=np.array([float(row['l'+k]) for k in 'xyz'])
        out.append(float(row['gz'])-(R@p+t)[2])
    return np.array(out)
def summary(e):
    return {'n':len(e),'rmse_m':float(np.sqrt(np.mean(e*e))) if len(e) else None,
            'mean_m':float(np.mean(e)) if len(e) else None,'sum_sq':float(e@e)}
def consistency(c,sub,pivot):
    if c is None or sub is None:return None
    dr=np.array(c['rpy_deg'][:2])-np.array(sub['rpy_deg'][:2])
    z=lambda x:(np.array(x['R'])@pivot+np.array(x['t_m']))[2]
    return {'angle_max_deg':float(np.max(np.abs(dr))),'pivot_z_delta_m':float(abs(z(c)-z(sub)))}
def evaluate(rows,al,t0,start,end,raw=False):
    rows=sorted(rows,key=lambda x:float(x['timestamp']))
    # A single 5 s validation block ends at decision time. Next disjoint 5 s
    # block is evaluated afterwards; never participates in selection.
    decisions=[]
    for decision in np.arange(math.ceil((start-t0)/BLOCK)*BLOCK,(end-t0)+1e-6,BLOCK):
        cutoff=t0+float(decision);train_end=cutoff-BLOCK
        valid=eligible(rows,train_end,cutoff,cutoff,raw)
        # Test observations are mature only after the future block. They are
        # used AFTER the candidate/gate is fixed, not for fitting or selection.
        test=eligible(rows,cutoff,cutoff+BLOCK,cutoff+BLOCK,raw)
        ref=asof(al,train_end); hf=summary(hf_errors(al,valid));frozen=summary(hf_errors(al,valid,ref)) if ref else summary(np.array([]))
        row={'decision_s':float(decision),'train_end_s':train_end-t0,'validation_count':len(valid),'test_count':len(test),'candidates':[],'selected':None}
        if len(valid)<LIMITS['min_validation_pairs'] or ref is None:
            row['reason']='insufficient_validation_or_reference';decisions.append(row);continue
        for w in WINDOWS:
            train=eligible(rows,train_end-w,train_end,train_end,raw)
            if len(train)<LIMITS['min_pairs'] or train_end-float(train[-1]['timestamp'])>LIMITS['max_last_pair_age_s']:continue
            for name in ('full6','joint','joint_block'):
                fn=lambda rr:full_fit(rr,al,train_end,w) if name=='full6' else joint_fit(rr,ref,name=='joint_block')
                c=fn(train)
                if c is None:continue
                # Compare independent perturbations of the training window:
                # remove oldest or newest 5 s; use same pivot for Z comparison.
                subsets=[fn([x for x in train if float(x['timestamp'])>train_end-w+BLOCK]),
                         fn([x for x in train if float(x['timestamp'])<=train_end-BLOCK])]
                cs=[consistency(c,s,np.array(c['pivot_lio_m'])) for s in subsets]
                ve=summary(err(c,valid))
                gates={'geometry':c['minor_rms_m']>=LIMITS['min_minor_rms_m'],
                       'finite_causal':c['last_t']<=train_end and ref[2]<train_end,
                       'subwindow_consistency':all(k is not None and k['angle_max_deg']<=LIMITS['max_angle_disagreement_deg'] and k['pivot_z_delta_m']<=LIMITS['max_pivot_height_disagreement_m'] for k in cs),
                       'validation_fresh':cutoff-float(valid[-1]['timestamp'])<=LIMITS['max_last_pair_age_s'],
                       'validation_frozen':frozen['rmse_m'] is not None and ve['rmse_m']<=LIMITS['validation_vs_frozen_ratio']*frozen['rmse_m'],
                       'validation_causal_hf':hf['rmse_m'] is not None and ve['rmse_m']<=LIMITS['validation_vs_causal_hf_ratio']*hf['rmse_m']}
                row['candidates'].append({'method':name,'window_s':w,'fit':c,'consistency':cs,
                    'validation':ve,'validation_hf':hf,'validation_frozen_hf':frozen,'gates':gates,'approved':all(gates.values())})
        approved=[c for c in row['candidates'] if c['approved']]
        # This sort observes validation and older samples ONLY.
        if approved:
            best=min(approved,key=lambda c:(c['validation']['rmse_m'],c['window_s'],c['method']))
            row['selected']={'method':best['method'],'window_s':best['window_s']}
        else:row['reason']='no_candidate_passes'
        # Independent test scores are reported for all candidates, but never
        # used to rank the current decision. Missing GNSS is NOT success.
        for c in row['candidates']:
            c['test']=summary(err(c['fit'],test))
            c['test_hf']=summary(hf_errors(al,test))
            c['test_frozen_hf']=summary(hf_errors(al,test,ref))
        decisions.append(row)
    selected=[]
    for d in decisions:
        if d['selected']:
            c=next(c for c in d['candidates'] if c['method']==d['selected']['method'] and c['window_s']==d['selected']['window_s'])
            if c['test']['n']>=LIMITS['min_validation_pairs'] and c['test_hf']['n']==c['test']['n']:selected.append(c)
    n=sum(c['test']['n'] for c in selected);rmse=lambda k: math.sqrt(sum(c[k]['sum_sq'] for c in selected)/n) if n else None
    z,h=rmse('test'),rmse('test_hf')
    stats={}
    for method in ('full6','joint','joint_block'):
        for w in WINDOWS:
            cs=[c for d in decisions for c in d['candidates'] if c['method']==method and c['window_s']==w]
            tested=[c for c in cs if c['test']['n']>=LIMITS['min_validation_pairs'] and c['test_hf']['n']==c['test']['n']]
            nn=sum(c['test']['n'] for c in tested)
            stats[f'{method}_{w}s']={'attempted':len(cs),'approved':sum(c['approved'] for c in cs),
                'gate_failures':{k:sum(not c['gates'][k] for c in cs) for k in cs[0]['gates']} if cs else {},
                'all_candidate_test_blocks':len(tested),'all_candidate_test_pairs':nn,
                'all_candidate_test_rmse_m':math.sqrt(sum(c['test']['sum_sq'] for c in tested)/nn) if nn else None,
                'matched_hf_rmse_m':math.sqrt(sum(c['test_hf']['sum_sq'] for c in tested)/nn) if nn else None}
    return {'limits':LIMITS,'decisions':decisions,'candidate_stats':stats,'candidate_decisions':sum(bool(d['candidates']) for d in decisions),
            'approved_decisions':sum(d['selected'] is not None for d in decisions),'independent_test_blocks':len(selected),
            'independent_test_pairs':n,'selected_test_z_rmse_m':z,'selected_test_hf_z_rmse_m':h,
            'predictive_gate_pass':len(selected)>=LIMITS['min_independent_test_blocks'] and z is not None and h is not None and z<=LIMITS['test_vs_causal_hf_ratio']*h}
def main():
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--historical',action='store_true');args=p.parse_args()
    report={'stage':'C3-C2','historical_input':args.historical,'shadow_only':True,'no_gt_in_selection':True,'production_promotion':False,'runs':{}}
    for name in ('R0','V0'):
        d=args.root/name
        rows=read_csv(d/'c1_gnss_pairs.csv');al=read_csv(d/'reference_alignment.csv')
        if name=='R0' and args.historical and not any(int(x['pair_valid']) for x in rows):
            report['runs'][name]={'available':False,'reason':'C1 raw diagnostic missing LIO pairs'};continue
        metrics=json.loads((d/'run10_metrics.json').read_text());t0=metrics['checkpoints'][0]['t']-metrics['checkpoints'][0]['t_relative_s']
        start=min(float(x['process_t']) for x in rows);end=max(float(x['process_t']) for x in rows)
        res=evaluate(rows,al,t0,start,end,raw=name=='R0');res['available']=True
        report['runs'][name]=res
    replay={} if args.historical else json.loads((args.root/'phase_c3c2_replay_report.json').read_text())
    report['replay_integrity_pass']=replay.get('all_integrity_pass',False)
    report['replay_reference_repeatability_pass']=replay.get('all_references_reproducible',False)
    report['candidate_for_factor_design_review']=bool(report['runs']['V0'].get('predictive_gate_pass')) and not args.historical and report['replay_integrity_pass'] and report['replay_reference_repeatability_pass']
    (args.root/('phase_c3c2_historical_shadow.json' if args.historical else 'phase_c3c2_shadow_report.json')).write_text(json.dumps(report,indent=2,allow_nan=False))
    print(json.dumps({n:{k:v for k,v in r.items() if k!='decisions'} for n,r in report['runs'].items()},indent=2))
if __name__=='__main__':main()
