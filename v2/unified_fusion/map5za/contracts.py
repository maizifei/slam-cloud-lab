"""Offline georeference and causal overlap diagnostics. No joint promotion."""
import collections,csv,math,sqlite3,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5xyz'))
import geo_next as p
R=p.R
def lock(name,root,file=H/'INPUT_LOCK.json'):p.lock(name,root,file)
def raw_mag(native):
    db=native/'native/measurements.sqlite3'
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        return [p.fix(b) for (b,) in c.execute("SELECT cdr FROM measurements WHERE topic='/ublox_gps_node/fix' ORDER BY record_ns,id")]
def raw_fp(c1):
    q=R.read(U/'map5h/LIO_LOCK.json');R.meta(q);R.tree(q,c1)
    with sqlite3.connect((c1/'f2a2-bag/f2a2-bag_0.db3').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as sql:
        return [p.fix(b) for (b,) in sql.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/rtk/fixed' ORDER BY m.timestamp,m.id")]
def simfit(x,y,tr,scale=False):
    a=x[tr]-x[tr].mean(0);b=y[tr]-y[tr].mean(0)
    theta=math.atan2(float(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0])),float(np.sum(a*b)))
    rot=Rotation.from_euler('z',theta).as_matrix()[:2,:2];s=float(np.sum((a@rot.T)*b)/np.sum(a*a)) if scale else 1.
    t=y[tr].mean(0)-s*rot@x[tr].mean(0)
    return x@rot.T*s+t-y,dict(yaw_deg=math.degrees(theta),scale=s,translation_m=t.tolist())
def mag(scene,native,match,vr,y,out):
    from pyproj import Transformer
    out.mkdir(parents=True,exist_ok=True)
    lock('map5IR3-MAG4D-'+scene+'-native-tape',native,U/'map5p/INPUT_LOCK.json')
    lock('map5P-MAG4D-'+scene+'-motion-match',match,U/'map5st/INPUT_LOCK.json')
    lock('map5VR1-MAG4D-'+scene+'-G-native-HF-stress',vr);lock('map5Y-MAG4D-'+scene+'-projection-hypothesis',y)
    points=R.read(y/'rows.json');matchrows={r['index']:r for r in R.read(match/'rows.json')}
    assert R.read(vr/'arm/report.json')['summary']['gnss_submitted']==0
    tf=Transformer.from_crs(4326,32652,always_xy=True);gn=raw_mag(native)
    gt=np.array([g[0] for g in gn],np.int64)
    valid=np.array([g[1]>=0 and np.isfinite(g[2]).all() and abs(g[2][0])>1 and np.isfinite(g[3]).all() and np.diag(g[3]).min()>0 for g in gn])
    gp=np.array([tf.transform(g[2][1],g[2][0]) if ok else (np.nan,np.nan) for g,ok in zip(gn,valid)])-np.array([450700.,3951500.])
    # Predeclared grid and identical rows for every hypothesis in each scene.
    grid=[-120,-90,-60,-30,-15,-5,0,5,15,30,60,90,120] if scene=='campus' else [-20,-10,-5,0,5,10,20]
    def query(t):
        j=int(np.searchsorted(gt,t))
        if not 0<j<len(gt) or not (valid[j-1] and valid[j]) or max(t-gt[j-1],gt[j]-t)>1200000000:return None
        f=(t-gt[j-1])/float(gt[j]-gt[j-1]);return (1-f)*gp[j-1]+f*gp[j]
    xs=[];ys=[];ids=[];ts=[]
    for row in points:
        t=row['epoch_ns'];x=np.array(matchrows[row['index']]['feedback']['T_output_map_imu'])[:2,3]
        targets=[query(t+dt*10**9) for dt in grid]
        if any(v is None for v in targets):continue
        assert np.max(abs(targets[grid.index(0)]-x-row['projection_residual_m']['52']))<1e-6
        xs.append(x);ys.append(targets);ids.append(row['index']);ts.append(t)
    x=np.array(xs);assert len(x)>=12,(scene,len(x))
    targets=np.array(ys);tr=np.arange(len(x))<int(np.ceil(.4*len(x)));assert tr.sum()>=5 and (~tr).sum()>=5
    res=[]
    for k,dt in enumerate(grid):
        z=targets[:,k]
        for mode in ('no_fit','rigid_SE2','scale_sensitivity_only'):
            if mode=='no_fit':err=x-z;param=dict(yaw_deg=0.,scale=1.,translation_m=[0.,0.])
            else:err,param=simfit(x,z,tr,mode=='scale_sensitivity_only')
            res.append(dict(offset_s=dt,model=mode,**param,train=p.metric(err[tr]),heldout=p.metric(err[~tr])))
    selected={m:min([r for r in res if r['model']==m],key=lambda a:a['train']['rms_m']) for m in ('no_fit','rigid_SE2','scale_sensitivity_only')}
    trace=list(csv.DictReader((vr/'arm/run/heading_candidates.csv').open()));span=[q for q in trace if float(q['span'])>=5.]
    gates=dict(total_windows=len(trace),span_5m_windows=len(span),weighted_valid=sum(int(r['valid']) for r in span),both_subwindows_valid=sum(all(int(r[k]) for k in ('valid','first_valid','second_valid')) for r in span),min_horizontal_fit_rmse_m=min(float(r['rmse']) for r in span),rmse_le_0p6=sum(float(r['rmse'])<=.6 for r in span),full_gate=sum(all(int(r[k]) for k in ('valid','first_valid','second_valid')) and float(r['rmse'])<=.6 and float(r['yaw_delta'])<=math.radians(12) for r in span))
    assert gates['full_gate']==0
    report=dict(stage='completed',scene=scene,original_Y_Utm52=R.read(y/'report.json')['metrics']['52'],common_epochs=len(x),train_indices=[i for i,b in zip(ids,tr) if b],heldout_indices=[i for i,b in zip(ids,tr) if not b],fit_on_early_40pct_only=True,selected_by_train_only=selected,all_hypotheses=res,heading_gate_counts=gates,not_physical_calibration=True,formal_admission=False,promotion=False)
    R.write(out/'report.json',report);print(report,flush=True)
def joint(scene,u,ur,m,c1,out):
    out.mkdir(parents=True,exist_ok=True)
    lock('map5U-FPV2-'+scene+'-GNSS-map-contract',u,U/'map5xyz/INPUT_LOCK.json')
    lock('map5UR1-FPV2-'+scene+'-georeference-sensitivity',ur)
    lock('map5T-FPV2-'+scene+'-M-HF-map-diagnostic',m,U/'map5uv/INPUT_LOCK.json')
    base=R.read(u/'report.json');rr=R.read(ur/'report.json');sel=rr['selected_by_train_objective_only']
    assert rr['old_thresholds_met'] and not rr['formal_admission'] and sel['offset_s']==.2
    rows=[r for r in R.read(u/'rows.json') if 'position_gnss_enu' in r and r['cohort'] in ('train','heldout')];by={r['index']:r for r in rows}
    residual=[r for r in R.read(ur/'residuals.json') if r['offset_s']==sel['offset_s'] and r['lever_enabled']==sel['lever_enabled']];assert len(residual)==1
    errors={r['index']:np.array(r['error_m']) for r in residual[0]['rows']}
    gn=raw_fp(c1);assert len(gn)==209
    gt=np.array([r[0] for r in gn],np.int64);origin=np.array(base['GNSS_origin_lla'])
    gp=np.array([p.enu(r[2],origin) for r in gn])
    A=Rotation.from_euler('z',sel['yaw_rad']).as_matrix();lever=np.array(sel['lever_imu_m']);delta=int(round(sel['offset_s']*1e9))
    trans=[];brackets={}
    for r in rows:
        t=r['association']['state_ns']+delta;j=int(np.searchsorted(gt,t));assert 0<j<len(gt) and max(t-gt[j-1],gt[j]-t)<=650000000
        f=(t-gt[j-1])/float(gt[j]-gt[j-1]);z=(1-f)*gp[j-1]+f*gp[j];T=np.array(r['T_map_imu'])
        trans.append(z+errors[r['index']]-A@(T[:3,3]+T[:3,:3]@lever));brackets[r['index']]=int(gt[j])
    # Reconstruct the exact frozen U-R1 fit, not a new fit.
    assert np.max(np.ptp(np.array(trans),axis=0))<1e-6
    T=np.eye(4);T[:3,:3]=A;T[:3,3]=np.mean(trans,axis=0)
    plan=R.read(m/'arm/plan.json');sched=R.read(m/'arm/schedule.json');assert plan['clean_map_count']==len(sched['observations'])
    held=set(base['heldout_indices']);train=set(base['train_indices'])
    validation_last=max(brackets[i] for i in held)
    retained_gn=gt-delta
    approval=max(plan['approval_ns'],validation_last)
    independent=[x for x in sched['observations'] if x['index'] not in held|train and x['source_ns']>approval]
    eligible_gn=retained_gn[retained_gn>approval]
    last=int(retained_gn[-1]);overlap=[x for x in independent if x['source_ns']<=last]
    # If all disjoint source validation must finish first, quantify how much
    # simultaneous independent map/GNSS remains. Do not reuse scored heldouts.
    report=dict(stage='completed',scene=scene,T_enu_map_hypothesis=T.tolist(),lever_imu_m=lever.tolist(),gnss_header_delta_ns=-delta,fit_boundary_hit=bool(abs(np.linalg.norm(lever)-.5)<1e-5 and abs(sel['offset_s'])==.2),no_new_fit=True,train_indices=sorted(train),heldout_indices=sorted(held),latest_validation_GNSS_record_header_ns=validation_last,existing_M_approval_ns=plan['approval_ns'],earliest_joint_approval_ns=approval,last_corrected_GNSS_ns=last,post_approval_gnss_header_count=len(eligible_gn),post_approval_overlap_s=max(0.,(last-approval)/1e9),independent_map_observations_after_approval=len(independent),independent_map_observations_during_GNSS=overlap,existing_anchor_uses_georef_heldout=plan['anchor_index'] in held,existing_witnesses_intersect_heldout=sorted(set(plan['witness_indices'])&held),online_latency_certified=False,formal_admission=False,promotion=False,scope='retrospective fit and schedule readiness only; cannot treat overlapping train/binding/heldout as independent online certificate')
    R.write(out/'report.json',report);print(report,flush=True)
if __name__=='__main__':
    mode,scene,*z=sys.argv[1:];globals()[mode](scene,*map(Path,z))
