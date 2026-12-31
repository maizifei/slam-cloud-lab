"""D07 standalone GNSS motion-consistency diagnostic, no map transform fit.
Historical MAG4D actual fusion receipts independently bound. Never feed GNSS."""
import csv,json,sys,collections as C
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4q'))
from nominal_score import read,write,sha,stat,Series,pose,ns
def enu(lla):
    lat,lon=np.deg2rad(lla[:,:2]).T;h=lla[:,2];a=6378137.;e2=6.6943799901413165e-3
    N=a/np.sqrt(1-e2*np.sin(lat)**2)
    p=np.column_stack(((N+h)*np.cos(lat)*np.cos(lon),(N+h)*np.cos(lat)*np.sin(lon),(N*(1-e2)+h)*np.sin(lat)))
    l,b=lat[0],lon[0];R=np.array([[-np.sin(b),np.cos(b),0],[-np.sin(l)*np.cos(b),-np.sin(l)*np.sin(b),np.cos(l)],[np.cos(l)*np.cos(b),np.cos(l)*np.sin(b),np.sin(l)]])
    return (p-p[0])@R.T
def main(query,join,circle,campus,out):
    report=read(query/'query-report.json');assert report['gnss_mode']=='standalone_nominal' and not report['gnss_lever_arm_verified']
    z=read(join/'report.json');assert not z['map_enu_qualified'] and z['heldout_horizontal_residual_m']['rms']>70
    f=list(csv.DictReader((query/'gnss-observations.csv').open()));assert len(f)==report['gnss_count']==823
    t=np.array([int(x['header_ns']) for x in f],np.int64);rec=np.array([int(x['record_ns']) for x in f],np.int64)
    assert np.all(np.diff(t)>0)
    xyz=enu(np.array([[float(x[k]) for k in ('lat','lon','alt')] for x in f]));var=np.array([[float(x[k]) for k in ('var_e','var_n','var_u')] for x in f])
    assert (var>0).all() and all(int(x['valid_cov'])==1 and int(x['status'])>=0 for x in f)
    a=np.load(query/'estimate.npy',allow_pickle=False);S=Series([ns(x) for x in a[:,0]],[pose(x) for x in a[:,1:]])
    Y=[S.at(int(k),maxgap=200_000_000)[0] for k in t];G={}
    for sec in (1,5,10,30):
        pairs=[]
        for i,s in enumerate(t):
            j=int(np.searchsorted(t,s+sec*10**9));c=[q for q in (j-1,j) if i<q<len(t)]
            if not c:continue
            j=min(c,key=lambda q:abs(int(t[q])-int(s)-sec*10**9))
            if abs(int(t[j])-int(s)-sec*10**9)>150_000_000 or Y[i] is None or Y[j] is None:continue
            a0=np.linalg.norm((xyz[j]-xyz[i])[:2]);b0=np.linalg.norm((Y[j][:3,3]-Y[i][:3,3])[:2])
            pairs.append([a0,b0,abs(a0-b0)])
        p=np.asarray(pairs);assert len(p)>700
        G[str(sec)]=dict(pairs=len(p),gps_horizontal_chord_m=stat(p[:,0]),lio_horizontal_chord_m=stat(p[:,1]),
            absolute_chord_length_difference_m=stat(p[:,2]),over_0p5m_plus_10pct=int(np.sum(p[:,2]>.5+.1*np.maximum(p[:,0],p[:,1]))))
    historical={}
    for k,v in [('circle_day_fwd_rev_06',circle),('campus_day_fwd_01',campus)]:
        r=read(v/'fusion-result.json');assert not r['reference_used'] and r['zero_lever_arm_assumed']
        historical[k]=dict(gnss_input=r['gnss'],actual_reported_gnss_submitted=r['hf']['gnss_submitted'],heading_locked=r['hf']['heading_locked'],
          global_samples=r['hf']['global_samples'],zero_lever_arm_assumed=True,diagnostic_only=True)
    assert historical['circle_day_fwd_rev_06']['actual_reported_gnss_submitted']==0
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',dict(stage='Map-4R-MAG4D-GNSS-eligibility',sequence=report['query'],valid_standalone_fixes=len(f),status_counts=dict(C.Counter(x['status'] for x in f)),
      record_minus_header_ms=stat((rec-t)/1e6),negative_record_minus_header_count=int(np.sum(rec<t)),covariance_sigma_horizontal_m=stat(np.sqrt(np.maximum(var[:,0],var[:,1]))),
      common_lio_interp=sum(x is not None for x in Y),chord_diagnostics=G,prior_heldout_map_gnss_horizontal_rms_m=z['heldout_horizontal_residual_m']['rms'],
      historical_other_sequences=historical,not_a_quality_gate=True,gnss_map_transform_qualified=False,gnss_joint_admission=False,formal_accuracy=False,promotion=False))
    print(json.dumps(dict(chords=G,historical=historical),indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
