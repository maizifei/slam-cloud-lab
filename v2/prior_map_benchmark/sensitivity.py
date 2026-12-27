"""Reduce checksummed E02-B, E02-B2, and optional E02-B3 artifacts. No raw positions exported."""
from score import read,rows,write,Path,sys,np,json,MODES
from prepare import digest,HERE
def reduce(base,grid,out,resolution=None):
    z=read(base/'D03.json');e=read(grid/'D03.json')
    assert z['complete'] and e['complete']
    assert z['map_sha256']==e['map_sha256'] and z['input_hashes']==e['input_hashes']
    assert z['binary_sha256']==e['binary_sha256']==read(HERE/'replay-request.json')['binary_sha256']
    trials={'combined':(base/'D03.csv',z['methods'])}
    for name,methods in e['trials'].items():
        trials[name.replace('D03_','') if name!='D03_combined' else 'repeat']=(grid/(name+'.csv'),methods)
    if resolution:
        f=read(resolution/'D03.json')
        assert f['complete'] and f['map_sha256']==z['map_sha256'] and f['input_hashes']==z['input_hashes']
        for name,methods in f['trials'].items():
            trials[name.replace('D03_','')]=(resolution/(name+'.csv'),methods)
    summary=[];paired={};flags={};nv={}
    for label,(path,methods) in trials.items():
        grouped=rows(path)
        assert len(grouped)==207*len(methods)
        for mode,meta in methods.items():
            data=[r for r in grouped if r['mode']==mode]
            ns=[int(r['ns']) for r in data]
            assert len(data)==len(set(ns))==207 and ns==sorted(ns)
            if not paired:stamps=ns
            assert ns==stamps
            a,xy,h,beta,lat=[np.array([float(r[k]) for r in data]) for k in ['accepted','xy_m','z_m','angle_deg','wall_ms']]
            ok=(a==1)&(xy<=.15)&(beta<=2.)
            danger=(a==1)&((xy>.3)|(beta>5))
            assert all(ok[i]==int(r['correct']) and danger[i]==int(r['danger']) for i,r in enumerate(data))
            assert [int(a.sum()),int(ok.sum()),int(danger.sum())]==[meta[k] for k in ('accepted','correct','danger')]
            assert np.all(np.isfinite([xy,h,beta,lat])) and all(int(r['finite']) for r in data)
            assert np.allclose(np.percentile(lat,[50,95]),meta['wall_ms'],atol=1e-6,rtol=0)
            vals=np.array([a,xy,h,beta])
            key=label+'_'+mode
            nv[key]=vals
            if label in ('repeat','leaf20'):
                orig=nv['combined_'+mode]
                assert np.array_equal(vals[0],orig[0]) and np.allclose(vals[1:],orig[1:],atol=1e-6,rtol=0)
            paired[key]=ok
            flags[key]=['G' if g else 'D' if d else 'A' if p else 'R' for g,d,p in zip(ok,danger,a)]
            s=dict(trial=label,mode=mode,n=len(data),accepted=int(a.sum()),correct=int(ok.sum()),danger=int(danger.sum()),
                xy_over30_accepted=int(((a==1)&(xy>.30)).sum()),angle_over5_accepted=int(((a==1)&(beta>5)).sum()),
                correct_and_abs_z_le15=int((ok&(abs(h)<=.15)).sum()),correct_3d_and_angle=int(((a==1)&(np.hypot(xy,h)<=.15)&(beta<=2)).sum()),
                median_all_xy_cm=round(float(np.median(xy)*100),3),median_all_angle_deg=round(float(np.median(beta)),3),
                accepted_p95_xy_cm=round(float(np.percentile(xy[a==1],95)*100),3),
                accepted_p95_angle_deg=round(float(np.percentile(beta[a==1],95)),3),
                wall_p50_ms=meta['wall_ms'][0],wall_p95_ms=meta['wall_ms'][1],target=meta['target_points'],input_csv_sha256=digest(path))
            summary.append(s)
    out.mkdir(exist_ok=True,parents=True)
    write(out/'jeplo.csv',summary)
    write(out/'jeplo_flags.csv',[dict(ns=t,**{k:v[i] for k,v in flags.items()}) for i,t in enumerate(stamps)])
    for key in ['combined_K1plain','combined_K2','combined_K3','zero_K1','leaf10_K1','leaf10_K2']:
        if key not in paired:continue
        a=paired['combined_K1'];b=paired[key]
        print(key,'K1 only/other only/both/neither',int((a&~b).sum()),int((~a&b).sum()),int((a&b).sum()),int((~a&~b).sum()))
if __name__=='__main__':reduce(*map(Path,sys.argv[1:]))
