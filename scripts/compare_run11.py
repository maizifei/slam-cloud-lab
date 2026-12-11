#!/usr/bin/env python3
"""Run11-B diagnostic report. Ablations do not constitute promotion or product gates."""
import csv,json,math,sys
from pathlib import Path
import yaml
root=Path(sys.argv[1])
tape=yaml.safe_load(Path(sys.argv[2]).read_text())['intervals_s']
ids=('D0','D1','D2','D3')
report={'phase':'B','diagnostic_only':True,'default_config_changed':False,'runs':{},'integrity':{},'all_cases_complete':False}
full={}
for name in ids:
    d=root/name
    if not (d/'status.txt').exists() or (d/'status.txt').read_text().strip()!='pass':
        report['runs'][name]=None
        continue
    m=json.loads((d/'run10_metrics.json').read_text())
    rows=list(csv.DictReader((d/'hold_decisions.csv').open()))
    if not rows: raise ValueError(f"{name}: no hold decisions")
    times=[float(r['timestamp']) for r in rows]
    assert all(a<b for a,b in zip(times,times[1:])),name
    held=[int(r['hold']) for r in rows]
    edges=[{'time':t,'hold':h} for i,(t,h) in enumerate(zip(times,held)) if i and h!=held[i-1]]
    if held[0]: edges.insert(0,{'time':times[0],'hold':1})
    bad_tape=sum(h!=int(any(a<=t<b for a,b in zip(tape[::2],tape[1::2]))) for t,h in zip(times,held)) if name=='D3' else None
    bad_raw=sum(h!=int(float(r['last_raw_eligible'])>0 and float(r['timestamp'])-float(r['last_raw_eligible'])>.5) for r,h in zip(rows,held)) if name=='D2' else None
    z=m['by_rtk_quality']['nonfixed']; centered=math.sqrt(max(0.,z['rmse_z']**2-z['mean_z']**2))
    report['runs'][name]={'all':m['all'],'fixed':m['by_rtk_quality']['fixed'],'nonfixed':z,'nonfixed_z_centered_std_m':centered,
      'quality':m['quality'],'correction':m['correction'],'world_step':m['world_step'],'odom_step':m['odom_step'],
      'gnss_buffered':m['factors']['GNSS_fixed']['buffered'],'hold_edges':edges,
      'hold_tape_disagreements':bad_tape,'raw_clock_disagreements':bad_raw,'gaps':m['gaps_min_5s'],
      'checkpoints':m['checkpoints'],'lio_sha256':m['lio_sha256']}
    full[name]=m
report['all_cases_complete']=all(name in full for name in ids)
if report['all_cases_complete']:
    ref=full['D0']
    for name,m in full.items():
        run=report['runs'][name]
        report['integrity'][name]={'complete_checkpoints':m['all']['n']==m['total_checkpoints'] and m['all']['ids']==ref['all']['ids'],
          'same_lio':m['lio_sha256']==ref['lio_sha256'],
          'coverage':m['lio_samples']>=.98*m['expected_lio_scans'] and m['global_duration_s']>=.99*ref['global_duration_s'],
          'fixed_ids':m['by_rtk_quality']['fixed']['ids']==ref['by_rtk_quality']['fixed']['ids'],
          'nonfixed_ids':m['by_rtk_quality']['nonfixed']['ids']==ref['by_rtk_quality']['nonfixed']['ids'],
          'clock_matches':run['hold_tape_disagreements'] in (None,0) and run['raw_clock_disagreements'] in (None,0)}
    biases={k:report['runs'][k]['nonfixed']['mean_z'] for k in ids}
    report['contrasts_m']={'combined_D1_minus_D0':biases['D1']-biases['D0'],
      'gnss_only_D2_minus_D0':biases['D2']-biases['D0'],
      'hold_only_D3_minus_D0':biases['D3']-biases['D0'],
      'interaction_difference_of_differences':biases['D1']-biases['D2']-biases['D3']+biases['D0']}
    # Existing Run10 accuracy gate remains the reference; report, do not promote.
    for name,m in full.items():
        b=ref['all']; a=m['all']
        report['runs'][name]['relative_accuracy_flags']={
          '3d_noninferior':a['rmse_3d']<=b['rmse_3d']+max(.02,.05*b['rmse_3d']),
          'z_noninferior':a['rmse_z']<=b['rmse_z']+max(.02,.05*b['rmse_z']),
          'fixed_noninferior':m['by_rtk_quality']['fixed']['rmse_3d']<=ref['by_rtk_quality']['fixed']['rmse_3d']+.02,
          'nonfixed_noninferior':m['by_rtk_quality']['nonfixed']['rmse_z']<=ref['by_rtk_quality']['nonfixed']['rmse_z']+.02}
report['all_integrity_pass']=report['all_cases_complete'] and all(all(g.values()) for g in report['integrity'].values())
(root/'phase_b_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
print(json.dumps({k:report[k] for k in ('all_cases_complete','all_integrity_pass','integrity')},indent=2))
print(json.dumps(report.get('contrasts_m',{}),indent=2))
for k,r in report['runs'].items():
    if r:
        print(k,json.dumps({x:r[x] for x in ('all','nonfixed','nonfixed_z_centered_std_m','hold_edges','gnss_buffered','correction','relative_accuracy_flags') if x in r}))
assert report['all_integrity_pass'],"Run11-B data integrity failed (not a candidate performance gate)"
