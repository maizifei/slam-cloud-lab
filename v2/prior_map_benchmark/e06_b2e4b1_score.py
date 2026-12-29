"""S1 E4-B1 independent online deadline score. No reference in runtime."""
import csv,json,math,sys
from pathlib import Path
import numpy as np
from e06_b2d2c_audit import read,rows,sha
from e06_b2e3b_score import main as score
from e06_b2e4b_pacing import RATES,target_ns,deadline_counts
BASELINE_SHA='8b4c11a7f6422adfd0d620b7ac99d8bd3ad0efa9e463d9f8dc6d64bd9ebce280'
EPOCH_SHA='86ed32bd93afff84452eb8b1c6f0efd525f5d4b00eb7c64ebbba4487c0a78bff'
def quant(values):
    a=np.asarray(values,dtype=float)
    assert len(a)>0 and np.isfinite(a).all() and np.all(a>=0)
    return dict(zip(('min','p50','p95','p99','max'),map(float,np.percentile(a,[0,50,95,99,100]))))
def main(profile,ev,native,cov,baseline,out):
    assert profile in RATES and sha(baseline/'result.json')==BASELINE_SHA and sha(baseline/'per-epoch.csv')==EPOCH_SHA
    orig=read(baseline/'result.json');r=read(native/'receipt.json')
    assert r['pacing_profile']==profile and r['pacing_rate']==list(RATES[profile])
    # Original strict score, freshly recomputed for FULL only. Verify all non-pacing factors vs E3 original.
    out.mkdir(parents=True,exist_ok=True);inp=out/'input';inp.mkdir()
    (inp/'FULL').symlink_to(native.resolve(),target_is_directory=True)
    score(ev,inp,cov,out/'strict',profiles=('FULL',))
    (inp/'FULL').unlink();inp.rmdir()
    strict=read(out/'strict/result.json')
    for k in ('fixed_input_lock','raw_input_lock','coverage_receipt_sha256','coverage_csv_sha256'):
        assert strict[k]==orig[k],(k,'frozen input changed')
    x=strict['results']['FULL'];assert x['map_variant']==orig['results']['FULL']['map_variant'] and strict['expected']==432
    sends=rows(native/'cloud-sends.csv')
    sl={int(v['stamp_ns']):v for v in sends};assert len(sl)==len(sends)
    lateness=[]
    for v in sends:
        t=int(v['target_mono_ns']);a=int(v['bag_ns']);p=int(v['sent_mono_ns'])
        assert t==target_ns(r['schedule_mono_ns'],r['first_bag_ns'],a,profile) and p>=t
        if v['seed_admitted']=='1':lateness.append((p-t)/1e6)
    epochs=[];delay=[];send_to_output=[];deadline_rows=[]
    for v in rows(out/'strict/per-epoch.csv'):
        assert v['profile']=='FULL'
        t=int(v['stamp_ns']);c=v['class'];send=sl[t];d=None;lat=None
        jitter=(int(send['sent_mono_ns'])-int(send['target_mono_ns']))/1e6
        if c!='missing':
            lat=float(v['send_to_output_ms']);d=lat+jitter
            assert d>=0 and lat>=0
            delay.append(d);send_to_output.append(lat)
        epochs.append((c,d));deadline_rows.append(dict(stamp_ns=t,**{'class':c},send_lateness_ms=jitter,send_to_output_ms=lat,scheduled_release_to_output_ms=d))
    assert len(epochs)==432 and len(delay)==x['metrics']['matched']
    with (out/'deadline-epochs.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(deadline_rows[0]));w.writeheader();w.writerows(deadline_rows)
    result=dict(stage='E06-B2-E4-B1',method='S1',dataset='D04',profile=profile,rate=RATES[profile][0]/RATES[profile][1],expected=432,metrics=x['metrics'],
        deadlines_ms=deadline_counts(epochs),matched_release_to_output_ms=quant(delay),matched_send_to_output_ms=quant(send_to_output),all_postseed_sender_lateness_ms=quant(lateness),
        resources=x['diagnostics'],receipt_sha256=sha(native/'receipt.json'),strict_score_sha256=sha(out/'strict/result.json'),deadline_epochs_sha256=sha(out/'deadline-epochs.csv'),
        host_cpu_sha256=sha(native/'cpu.txt'),formal_accuracy=False,promotion=False,rank_allowed=False,
        qualification='one independent runner per pacing profile; wall deadline; matched latency excludes missing, deadline counts retain all reference epochs; frozen external LIO resource not included')
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(profile,result['deadlines_ms'],result['matched_release_to_output_ms'],result['all_postseed_sender_lateness_ms'])
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
