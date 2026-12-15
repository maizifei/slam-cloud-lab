"""Inventory Campus across split Kaggle datasets; download only GT/RTK/config sidecars.
Select natural outage candidates by GNSS input quality and time/size constraints,
not estimator results. Bag filename time bounds are provisional until ROS bag audit.
"""
import collections,datetime as dt,json,math,os,pathlib,re,shutil,sys
import numpy as np
import yaml
from remote_split import RemoteSplit,manifest

E=pathlib.Path('evidence/run13c1');E.mkdir(parents=True,exist_ok=True)
side=E/'sidecars';side.mkdir(exist_ok=True)
def save(n,x):(E/n).write_text(json.dumps(x,indent=2))
rows=manifest();save('volume_manifest.json',rows)
with RemoteSplit(rows,E) as z:
    entries=z.directory();save('archive_members.json',entries)
    bags=sorted((x for x in entries if x['name'].lower().endswith('.bag')),key=lambda x:x['name'])
    assert bags,'no ROS1 bags'
    prefixes=sorted({str(pathlib.PurePosixPath(x['name']).parent) for x in bags})
    print('Campus archive bags:',json.dumps([{k:x[k] for k in ('name','bytes','compressed_bytes','disk')} for x in bags],indent=2))
    chosen=[x for x in entries if any(x['name'].startswith(p+'/') for p in prefixes) and
            (x['name'].endswith(('/GroundTruth.TXT','/config.yaml')) or
             ('/GNSS/raw/' in x['name'] and re.search(r'/rtk[^/]*\.(txt|pos)$',x['name'],re.I)))]
    assert chosen,'no candidate sidecars'
    report=[]
    for x in sorted(chosen,key=lambda x:x['header']):
        if x['bytes']>25*1024**2:raise ValueError('unexpected large metadata')
        dst=side/x['name'];assert dst.resolve().is_relative_to(side.resolve())
        report.append(z.extract(x,dst));save('extraction.json',report)
def epoch(s):return dt.datetime.strptime(s,'%Y/%m/%d %H:%M:%S.%f').replace(tzinfo=dt.timezone.utc).timestamp()-18
def read_rtk(path):
    lines=path.read_text(errors='strict').splitlines()
    assert any('GPST' in l and all(k in l for k in ('sdn','sde','sdu')) for l in lines[:25]),'not standard GPST RTKLIB covariance format'
    out=[]
    for l in lines:
        if not l.strip() or l.startswith('%'):continue
        f=l.split();t=epoch(' '.join(f[:2]));lat,lon,h=map(float,f[2:5]);q=int(f[5])
        n,e,u,ne,eu,un=map(float,f[7:13])
        sq=lambda x:math.copysign(x*x,x)
        cov=np.array([[e*e,sq(ne),sq(eu)],[sq(ne),n*n,sq(un)],[sq(eu),sq(un),u*u]])
        valid=bool(np.isfinite(cov).all() and np.linalg.eigvalsh(cov).min()>0 and all(map(math.isfinite,(lat,lon,h))))
        out.append([t,lat,lon,h,q,valid])
    a=np.array(out);assert a.ndim==2 and len(a)>0 and np.all(np.diff(a[:,0])>0)
    return a
def gaps(ts,start,end):
    return [dict(last_fixed_utc=float(a),next_fixed_utc=float(b),last_fixed_from_filename_start_s=float(a-start),gap_between_fixes_s=float(b-a),missing_nominal_epochs=float(max(0,b-a-1))) for a,b in zip(ts,ts[1:]) if b-a>=5]
def span(a):
    if not len(a):return 0.
    return float(np.hypot(np.ptp(a[:,1])*111000,np.ptp(a[:,2])*95000))
records=[]
for x in bags:
    rel=pathlib.PurePosixPath(x['name']);seq=str(rel.parent);p=side/seq
    rec=dict(sequence=seq,bag=x['name'],bag_bytes=x['bytes'],compressed_bytes=x['compressed_bytes'],eligible=False)
    records.append(rec)
    try:
        assert len([b for b in bags if pathlib.PurePosixPath(b['name']).parent==rel.parent])==1,'multiple bag members: require explicit selection'
        ubx=[v['name'] for v in entries if v['name'].startswith(seq+'/GNSS/raw/') and v['name'].endswith('.ubx')]
        rec['ubx_members']=ubx
        assert len(ubx)==1,'raw UBX time verification unavailable or ambiguous'
        rtk=list(p.glob('GNSS/raw/rtk*.txt'));assert len(rtk)==1,'RTK TXT not unique/available'
        gt=np.loadtxt(p/'GroundTruth.TXT');assert gt.ndim==2 and gt.shape[1]==8 and np.isfinite(gt).all() and np.all(np.diff(gt[:,0])>0),'invalid truth rows'
        cfg=yaml.safe_load((p/'config.yaml').read_text().replace('%YAML:1.0',''))
        assert np.array(cfg['antlever']).shape==(3,) and np.array(cfg['body_T_lidar']).size==16,'missing calibration'
        # Bag filename is local China time for the verified B3 bags; never mistake
        # this estimate for exact recording time. Conservative size-derived horizon
        # only for candidate ranking; actual ROS bag start/end is checked in C2.
        start=dt.datetime.strptime(rel.name,'%Y-%m-%d-%H-%M-%S.bag').replace(tzinfo=dt.timezone(dt.timedelta(hours=8))).timestamp()
        a=read_rtk(rtk[0]);gps0=315964800;week=math.floor((a[0,0]-gps0+18)/604800)
        gt_utc=gt[:,0]+gps0+week*604800-18
        end=min(float(a[-1,0]),float(gt_utc[-1]),start+x['bytes']/15e6)
        assert end-start>120,'sidecar overlap/size proxy too short'
        sub=a[(a[:,0]>=start)&(a[:,0]<=end)]
        fixed=sub[(sub[:,4]==1)&(sub[:,5]==1)]
        pref=fixed[fixed[:,0]<start+180]
        gg=gaps(fixed[:,0],start,end)
        post=[g for g in gg if g['last_fixed_utc']>=start+60]
        longest=max((g['gap_between_fixes_s'] for g in post),default=0)
        ncal=int(np.sum(fixed[:,0]<=fixed[0,0]+30)) if len(fixed) else 0
        rec.update(filename_start_utc=start,provisional_audit_end_utc=end,provisional_duration_s=end-start,
          time_bounds='filename UTC+8 and conservative bag-size proxy; not actual ROS bag bounds',
          rtk_file=rtk[0].name,rtk_rows_total=len(a),rtk_q_total=dict(collections.Counter(int(i) for i in a[:,4])),
          rtk_q_proxy=dict(collections.Counter(int(i) for i in sub[:,4])),
          fixed_valid_proxy=len(fixed),first180_fixed=len(pref),first180_fixed_span_m=span(pref),initial_fixed_30s=ncal,
          gt_rows=len(gt),gt_overlap_proxy=int(np.sum((gt_utc>=start)&(gt_utc<=end))),
          longest_bounded_gap_after60_proxy_s=longest,interfix_gaps_proxy=post,gt_frame_verified=False)
        # Skip >15 GiB raw bags for this first controlled evaluation (no truncation).
        rec['eligible']=bool(x['bytes']<=15*1024**3 and len(fixed)>=100 and len(pref)>=20 and span(pref)>=5 and ncal>=15 and longest>=10 and rec['gt_overlap_proxy']>=100)
    except Exception as ex:rec['audit_error']=str(ex)
save('sequence_audit.json',records)
eligible=sorted([r for r in records if r['eligible']],key=lambda r:(-r['longest_bounded_gap_after60_proxy_s'],r['bag_bytes'],r['sequence']))
# Limit this first evaluation to two complete short sequences with real gaps.
selected=eligible[:2]
save('selection.json',selected)
print('Candidate audit:',json.dumps([{k:v for k,v in r.items() if k!='interfix_gaps_proxy'} for r in records],indent=2))
print('Selected candidates:',json.dumps(selected,indent=2))
with open(os.environ['GITHUB_OUTPUT'],'a') as f:
    f.write('matrix='+json.dumps({'include':[{'sequence':r['sequence']} for r in selected]},separators=(',',':'))+'\n')
    f.write(f'count={len(selected)}\n')
if not selected:
    print('No candidate passed quality and disk preflight; no replay will be launched.')
