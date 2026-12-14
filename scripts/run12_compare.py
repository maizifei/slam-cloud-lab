#!/usr/bin/env python3
"""Separate execution validity from candidate performance. No automatic promotion."""
import json,sys,math,csv
from pathlib import Path
SEQ=('construction_seq2','construction_seq1','stadtgarten_seq1','stadtgarten_seq2')
def dump(p,d):
    p.write_text(json.dumps(d,indent=2,allow_nan=False));print(p,d.get('all_integrity_pass'))
def read(p):return json.loads(p.read_text())
def gates(a,b):
    # a candidate, b reference. Existing Run10 tolerances, plus paired XY noninferiority.
    out={}
    def le(k,x,y,tol):out[k]=x is not None and y is not None and x<=y+tol
    for k in ('rmse_3d','rmse_xy','rmse_z'):
        v=b['all'][k];le(k,a['all'][k],v,max(.02,.05*v))
    for group,k in [('fixed','rmse_3d'),('nonfixed','rmse_z')]:
        le(group,a['by_rtk_quality'][group][k],b['by_rtk_quality'][group][k],.02)
    le('correction',a['correction']['position_m']['max'],b['correction']['position_m']['max'],.05)
    le('rotation',a['correction']['rotation_deg']['max'],b['correction']['rotation_deg']['max'],.5)
    le('local_step',a['odom_step']['max_m'],b['odom_step']['max_m'],.05)
    out['factor_coverage']=a['factors']['GNSS_fixed']['buffered']>=.8*b['factors']['GNSS_fixed']['buffered']
    out['quality_log']=a['quality']['rows']>0
    ga,gb=a['gaps_min_5s'],b['gaps_min_5s']
    out['same_gap_definitions']=[(g['start_s'],g['end_s']) for g in ga]==[(g['start_s'],g['end_s']) for g in gb]
    for i,(g,h) in enumerate(zip(ga,gb),1):
        if g['recovered'] and h['recovered']:
            for metric in ('rtk_return_20s','until_next_gap'):
                le(f'gap_{i}_{metric}',g['recovery_quality'][metric]['position_m']['max'],h['recovery_quality'][metric]['position_m']['max'],.05)
    return out
def seq_report(root,seq):
    r={'sequence':seq,'runs':{},'integrity':{},'performance':{},'promotion':False}
    for name in ('R0','V0'):
        d=root/name
        try:
            m=read(d/'run10_metrics.json');r['runs'][name]=m
            pairs=list(csv.DictReader((d/'c1_gnss_pairs.csv').open()))
            factors=list(csv.DictReader((d/'factor_events.csv').open()))
            gnss={float(x['measurement_timestamp']) for x in factors if x['measurement']=='GNSS_fixed' and x['status']=='buffered'}
            ts=[float(x['timestamp']) for x in pairs]
            check={'replay_pass':(d/'status.txt').read_text().strip()=='pass',
                'correct_sequence':m['sequence']==seq,
                'checkpoint_complete':m['all']['n']==m['total_checkpoints'] and len(set(m['all']['ids']))==m['total_checkpoints'],
                'lio_coverage':m['lio_samples']>=.98*m['expected_lio_scans'],
                'heading_locked':m['adapter']['heading_locked'],
                'pairs_valid_98pct':bool(pairs) and sum(int(x['pair_valid']) for x in pairs)>=.98*len(pairs),
                'pairs_ordered':all(x<y for x,y in zip(ts,ts[1:])),
                'pairs_causal':all(float(x['timestamp'])<=float(x['process_t']) for x in pairs),
                'no_probe':all(not int(x['probe']) for x in pairs),
                'submitted_pairs_match':{float(x['timestamp']) for x in pairs if int(x['submitted'])}==gnss,
                'no_association_rejects':all(x['association_rejected']==0 and x['buffer_rejected']==0 for x in m['factors'].values())}
            # Full C3 lifecycle audit, with hold-specific observations separated.
            from c3_lifecycle import summarize
            from compare_run11c3c2 import key_events
            m['alignment_keys']=key_events(d/'hf.log')
            h=[];prev=False
            for x in csv.DictReader((d/'hold_decisions.csv').open()):
                now=int(x['hold'])==1
                if now!=prev:h.append({'hold':now,'time':float(x['timestamp']),'last_trusted':float(x['last_quality_trusted']),'last_submitted':float(x['last_submitted'])})
                prev=now
            m['hold_edges']=h
            life,lc=summarize(d,m,2.)
            m['lifecycle']=life
            r.setdefault('boundary_diagnostics',{})[name]={k:v for k,v in lc.items() if k in ('boundary_and_gnss_key_found','last_gnss_x_marginalized','boundary_lio_key_matches')}
            check.update({'c3_'+k:v for k,v in lc.items() if k not in r['boundary_diagnostics'][name]})
            r['integrity'][name]=check
        except Exception as e:
            r['integrity'][name]={'complete':False,'error':str(e)}
    if (root/'conversion.json').exists():
        cv=read(root/'conversion.json');r['conversion']=cv
        for name,m in r['runs'].items():
            ta=cv.get('terminal_empty_audit',{})
            active=ta.get('active_lidar_count',cv['input']['/livox/lidar'])
            r.setdefault('raw_lio_coverage_fraction',{})[name]=m['lio_samples']/cv['input']['/livox/lidar']
            r['integrity'][name]['active_lio_coverage']=m['lio_samples']>=.98*active
            r['integrity'][name]['conversion_accounted']=cv['written']['/livox/lidar']+cv.get('invalid_lidar_count',0)==cv['input']['/livox/lidar'] and ta.get('interior_pass',cv.get('invalid_lidar_fraction',0)<=.002) and (ta.get('count',0)==0 or ta.get('classified',False))
    r['paired']={}
    if len(r['runs'])==2:
        b,a=r['runs']['R0'],r['runs']['V0']
        r['paired']={'identical_lio_hash':a['lio_sha256']==b['lio_sha256'],'same_control_ids':set(a['all']['ids'])==set(b['all']['ids'])}
        try:r['performance']=gates(a,b)
        except Exception as e:r['performance']={'evaluable':False};r['performance_error']=str(e)
    r['all_integrity_pass']=len(r['integrity'])==2 and all(all(v is True for v in c.values()) for c in r['integrity'].values()) and bool(r['paired']) and all(r['paired'].values())
    r['candidate_pass']=r['all_integrity_pass'] and bool(r['performance']) and all(r['performance'].values())
    dump(root/'run12_sequence.json',r)
    return r['all_integrity_pass']
def aggregate(root,out):
    r={'sequences':{},'missing':[],'promotion':False}
    for s in SEQ:
        p=list((root/f'run12-{s}').rglob('run12_sequence.json'))
        if len(p)!=1:r['missing'].append(s);continue
        x=read(p[0]);r['sequences'][s]=x
    r['all_integrity_pass']=not r['missing'] and all(x['all_integrity_pass'] for x in r['sequences'].values())
    r['pooled']={}
    for name in ('R0','V0'):
        m=[x['runs'][name] for x in r['sequences'].values() if name in x['runs']]
        if len(m)!=4:continue
        n=sum(x['all']['n'] for x in m)
        r['pooled'][name]={'n':n,**{k:math.sqrt(sum(x['all']['n']*x['all'][k]**2 for x in m)/n) for k in ('rmse_3d','rmse_xy','rmse_z')}}
    r['all_87_control_points']=len(r['pooled'])==2 and all(x['n']==87 for x in r['pooled'].values())
    r['all_integrity_pass']=r['all_integrity_pass'] and r['all_87_control_points']
    r['candidate_cross_sequence_pass']=r['all_integrity_pass'] and all(x['candidate_pass'] for x in r['sequences'].values())
    dump(out,r)
    return r['all_integrity_pass']
if __name__=='__main__':
    ok=aggregate(Path(sys.argv[2]),Path(sys.argv[3])) if sys.argv[1]=='--aggregate' else seq_report(Path(sys.argv[1]),sys.argv[2])
    sys.exit(0 if ok else 1)
