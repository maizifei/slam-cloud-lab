"""Run11-C3 graph lifecycle audit. Read actual GTSAM Result and timestamp maps.
No predicted marginalization is substituted for observed removal.
"""
import csv,math
from collections import defaultdict
from pathlib import Path
def symbol(k):return chr(k>>56)
UPDATE_NAMES=('id','lag','latest_before','effective_latest','latest_after','cutoff','depth','new_factors','x_before','x_after','r_before','r_after','n_marginalized','n_expired','marginal_factors','deleted_factors')
KEY_NAMES=('update_id','key','before','after','input','marginalized','expired')
FACTOR_NAMES=('measurement','timestamp','state_timestamp','x_key','r_key','n_x','n_r')
ALIGN_NAMES=('state_timestamp','key','creation_timestamp','dictionary_timestamp','steps_optimized','roll_rad','pitch_rad','yaw_rad','tx','ty','tz','c00','c11','c22','c33','c44','c55','c23','c24','c25')
def parse_rows(p):
    out={name:[] for name in ('UPDATE','KEY','FACTOR','ALIGN','UPDATE_EXCEPTION','UNTRACKED_UPDATE')}
    schema={'UPDATE':(UPDATE_NAMES,(int,float,float,float,float,float,int,int,int,int,int,int,int,int,int,int)),
            'KEY':(KEY_NAMES,(int,int,float,float,float,int,int)),
            'FACTOR':(FACTOR_NAMES,(str,float,float,int,int,int,int)),
            'ALIGN':(ALIGN_NAMES,(float,int,float,float,int)+(float,)*15)}
    for line in p.open(errors='replace'):
        idx=line.find('HF_C3_')
        if idx<0:continue
        vals=line[idx+6:].strip().split(',')
        name=vals.pop(0)
        if name not in out:raise ValueError('unknown C3 log type '+name)
        if name not in schema:
            out[name].append(vals);continue
        fields,types=schema[name]
        if len(vals)!=len(fields):raise ValueError(f'malformed C3 log {name}: {line[:240]}')
        row=dict(zip(fields,(typ(x) for typ,x in zip(types,vals))))
        if not all(not isinstance(x,float) or math.isfinite(x) for x in row.values()):
            raise ValueError('nonfinite C3 row '+name)
        out[name].append(row)
    return out
def write_csv(p,rows,fields):
    with p.open('w') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def audit_maps(updates,keys,expected_lag):
    by=defaultdict(list);hist=defaultdict(list)
    for k in keys:by[k['update_id']].append(k);hist[k['key']].append(k)
    state={}
    flags={'updates_present':bool(updates),'update_ids_contiguous':[u['id'] for u in updates]==list(range(1,len(updates)+1)),
           'lag_matches':all(u['lag']==expected_lag for u in updates),
           'cutoff_equation':all(abs(u['effective_latest']-u['lag']-u['cutoff'])<1e-6 for u in updates),
           'key_update_references':set(by)<=set(u['id'] for u in updates),'map_chain_consistent':True,
           'removed_key_result_consistent':True,'marginalization_observed':False}
    for u in updates:
        counts=lambda c:sum(symbol(k)==c for k in state)
        flags['map_chain_consistent'] &= counts('x')==u['x_before'] and counts('r')==u['r_before']
        seen=set();marg=0;expired=0
        for k in by[u['id']]:
            key=k['key'];a,b=k['before'],k['after']
            flags['map_chain_consistent'] &= key not in seen and symbol(key) in ('x','r') and abs(state.get(key,-1.)-a)<1e-6
            seen.add(key)
            if b>=0:state[key]=b
            else:state.pop(key,None)
            m,e=k['marginalized'],k['expired'];marg+=m;expired+=e
            flags['removed_key_result_consistent'] &= m in (0,1) and e in (0,1) and not (m and e) and (not (m or e) or b<0)
        flags['removed_key_result_consistent'] &= marg<=u['n_marginalized'] and expired<=u['n_expired']
        flags['marginalization_observed'] |= marg>0
        flags['map_chain_consistent'] &= counts('x')==u['x_after'] and counts('r')==u['r_after']
    return flags,hist
def lifetime_at(hist,key,uid):
    """Actual key timestamp in map at update entry/exit; -1 means absent."""
    previous=-1.
    for row in hist.get(key,[]):
        if row['update_id']==uid:return row['before'],row['after']
        if row['update_id']>uid:break
        previous=row['after']
    return previous,previous
def summarize(d,metrics,lag):
    rows=parse_rows(d/'hf.log'); u=rows['UPDATE']; k=rows['KEY']; f=rows['FACTOR']; a=rows['ALIGN']
    for fname,rr,fields in [('c3_updates.csv',u,UPDATE_NAMES),('c3_keys.csv',k,KEY_NAMES),('c3_factor_keys.csv',f,FACTOR_NAMES),('c3_alignment_states.csv',a,ALIGN_NAMES)]:write_csv(d/fname,rr,fields)
    flags,hist=audit_maps(u,k,lag)
    flags['no_untracked_updates']=not rows['UNTRACKED_UPDATE']
    flags['no_update_exceptions']=not rows['UPDATE_EXCEPTION']
    fm={(r['measurement'],r['timestamp']):r for r in f}
    buffered={(r['measurement'],float(r['measurement_timestamp'])):float(r['state_timestamp'])
        for r in csv.DictReader((d/'factor_events.csv').open()) if r['status']=='buffered'
        and r['measurement'] in ('GNSS_fixed','LioAbsolute')}
    flags['factor_key_logs_complete']=len(fm)==len(f) and fm.keys()==buffered.keys() and bool(fm)
    flags['factor_key_semantics']=all(r['n_x']==1 and symbol(r['x_key'])=='x' and
        (r['n_r']==1 and symbol(r['r_key'])=='r' if r['measurement']=='LioAbsolute' else r['n_r']==0 and r['r_key']==0)
        and (j in buffered and abs(r['state_timestamp']-buffered[j])<1e-6) for j,r in fm.items())
    flags['alignment_state_logs_present']=bool(a) and all(symbol(r['key'])=='r' and r['key'] in hist for r in a)
    flags['actual_created_keys_enter_map']=all(any(r['after']>=0 and r['before']<0 for r in hist.get(e['new'],[])) for e in metrics['alignment_keys'])
    flags['lifecycle_has_reference_marginalization']=any(r['marginalized'] for r in k if symbol(r['key'])=='r')
    um={j['id']:j for j in u}
    t0=metrics['checkpoints'][0]['t']-metrics['checkpoints'][0]['t_relative_s']
    e=next((r for r in metrics['hold_edges'] if r['hold']),None)
    pre=[r for r in metrics['alignment_keys'] if e is not None and r['t']<=e['time']]
    last=e['last_trusted'] if e and e['last_trusted']>0 else e['last_submitted'] if e else -1.
    gnss=fm.get(('GNSS_fixed',last))
    key=pre[-1] if pre else None
    new_row=next((r for r in hist.get(key['new'],[]) if r['before']<0 and r['after']>=0),None) if key else None
    flags['boundary_and_gnss_key_found']=bool(gnss and key and new_row and new_row['update_id'] in um)
    boundary=None
    if flags['boundary_and_gnss_key_found']:
        uid=new_row['update_id'];update=um[uid]
        x=gnss['x_key']; xb,xa=lifetime_at(hist,x,uid)
        oldb,olda=lifetime_at(hist,key['old'],uid)
        xr=[r for r in hist.get(x,[]) if r['marginalized']]
        adds=[r['update_id'] for r in hist.get(x,[]) if r['before']<0 and r['after']>=0]
        marginal=xr[0] if xr else None
        m_update=um[marginal['update_id']] if marginal else None
        if marginal and marginal['update_id']==uid:relation='marginalized_in_rekey_update'
        elif xb>=0 or xa>=0:relation='present_at_rekey_update'
        elif marginal and marginal['update_id']<uid:relation='marginalized_before_rekey'
        elif adds and min(adds)>uid:relation='not_yet_in_map_at_rekey'
        else:relation='absent_other_or_unknown'
        flags['last_gnss_x_marginalized']=bool(marginal)
        flags['boundary_lio_key_matches']=fm.get(('LioAbsolute',key['t']),{}).get('r_key')==key['new']
        boundary={'last_trusted_gnss_t_s':last-t0,'last_gnss_associated_state_s':gnss['state_timestamp']-t0,'last_gnss_x_key':x,
                  'last_pre_hold_rekey_s':key['t']-t0,'old_r_key':key['old'],'new_r_key':key['new'],
                  'actual_rekey_update':uid,'rekey_update_effective_latest_s':update['effective_latest']-t0,
                  'rekey_cutoff_s':update['cutoff']-t0,'last_gnss_x_before_rekey_stamp_s':xb-t0 if xb>=0 else None,
                  'last_gnss_x_after_rekey_stamp_s':xa-t0 if xa>=0 else None,
                  'old_r_before_rekey_stamp_s':oldb-t0 if oldb>=0 else None,'old_r_after_rekey_stamp_s':olda-t0 if olda>=0 else None,
                  'last_gnss_x_relation_to_rekey':relation,'last_gnss_x_actual_marginalized_update':marginal['update_id'] if marginal else None,
                  'last_gnss_x_marginalization_time_s':m_update['effective_latest']-t0 if m_update else None,
                  'last_gnss_x_marginal_delta_to_rekey_s':m_update['effective_latest']-update['effective_latest'] if m_update else None,
                  'last_gnss_x_marginal_input_stamp_s':marginal['input']-t0 if marginal and marginal['input']>=0 else None,
                  'last_gnss_x_marginal_previous_stamp_s':marginal['before']-t0 if marginal and marginal['before']>=0 else None}
    else:
        flags['last_gnss_x_marginalized']=False;flags['boundary_lio_key_matches']=False
    snap={}
    for time in (100,108,110,112,113,115,120,160,300,500,573,575):
        prev=[r for r in a if r['state_timestamp']<=t0+time]
        if prev:
            r=max(prev,key=lambda r:r['state_timestamp'])
            snap[str(time)]={'actual_state_time_s':r['state_timestamp']-t0,'key':r['key'],
                'yaw_deg':math.degrees(r['yaw_rad']),'roll_deg':math.degrees(r['roll_rad']),'pitch_deg':math.degrees(r['pitch_rad']),
                'translation_m':[r['tx'],r['ty'],r['tz']],'centered_cov_yaw_rad2':r['c22'],
                'centered_cov_translation_trace':r['c33']+r['c44']+r['c55'],
                'centered_cov_yaw_translation':[r['c23'],r['c24'],r['c25']]}
    return {'n_updates':len(u),'n_key_events':len(k),'n_factor_keys':len(f),'n_alignment_states':len(a),
             'lag_s':lag,'n_exceptions':len(rows['UPDATE_EXCEPTION']),'exceptions':rows['UPDATE_EXCEPTION'],
             'total_marginalization_keys':sum(x['n_marginalized'] for x in u),'total_expired_pending':sum(x['n_expired'] for x in u),
             'total_marginal_factors':sum(x['marginal_factors'] for x in u),'total_deleted_factors':sum(x['deleted_factors'] for x in u),
             'max_active_x':max((x['x_after'] for x in u),default=0),'max_active_r':max((x['r_after'] for x in u),default=0),
             'boundary':boundary,'alignment_snapshots':snap},flags
