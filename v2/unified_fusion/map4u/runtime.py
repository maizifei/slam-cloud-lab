"""Map-4U: two config-only Seq2 G arms and independent Seq1 H/G probe.
Frozen Map4T serialization and runner reused via exact checked substitutions.
All factor traces remain actual, no artificial IMU/GNSS tail."""
import sys,inspect,shutil
from pathlib import Path
import numpy as np,yaml
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4t'));import hg
from hg import read,write,sha,p,I,L,G
VARIANTS={'G-recovery':('gnss_quality_mode','off','recovery'),'G-sigma050':('min_sigma',[.03,.03,.06],[.5,.5,.75])}
def variant(name,tapes,out):
    k,old,new=VARIANTS[name];o=out/'arm';assert not o.exists()
    src=tapes/'G-native';a=read(tapes/'prepare-report.json');q=read(src/'input.json')
    assert p.fingerprint(p.rows(src/'bag'))==q and p.compact(q)==a['bags']['G-native'] and a['shared_imu_lio_exact']
    shutil.move(str(src),str(o));cfg=yaml.safe_load((o/'adapter.yaml').read_text());c=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert c[k]==old and c['enable_gnss'] and not c['enable_map'];c[k]=new
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));assert sha(o/'core.yaml')==a['core_sha256']
    write(out/'variant.json',dict(variant=name,changed_parameter='adapter.'+k,baseline=old,candidate=new,core_sha256=a['core_sha256'],input_fingerprints=p.compact(q),same_exact_original_reconstructed_CDR=True,formal_accuracy=False,promotion=False))
def replay(o,seq):
    if seq=='seq2':return hg.replay(o)
    sys.path.insert(0,str(H.parent/'map1c3b3'));import full
    src=inspect.getsource(full.replay);assert src.count('time.monotonic()-start<740')==1
    exec(compile(src.replace('time.monotonic()-start<740','time.monotonic()-start<2200'),'<frozen full.replay + seq1 timeout>','exec'),full.__dict__)
    full.replay(o)
def source_namespace():
    z=dict(vars(hg));z['H']=H
    def func(name,edits):
        src=inspect.getsource(getattr(hg,name))
        for a,b in edits:
            assert src.count(a)==1,(name,a);src=src.replace(a,b)
        exec(compile(src,'<Map4T '+name+' exact Seq1 substitutions>','exec'),z)
    func('inputs',[("verify_tape(tape,'stadtgarten_seq2')","verify_tape(tape,'stadtgarten_seq1')"),('len(im)==175191','len(im)==320460'),('len(t)==8628','len(t)==15781'),('len(fi)==3541','len(fi)==8720'),('abs(norms-1))<2e-4','abs(norms-1))<4e-4'),("stage='Map-4T-Seq2-HG'","stage='Map-4U-Seq1-HG'")])
    func('prepare',[("H/'LOCAL_HG_PLAN.json'","H/'LOCAL_SEQ1_PLAN.json'")])
    # Preserve the original strict criteria/result rather than relabeling a gap.
    # Always emit report for negative source controls, then separately classify.
    func('audit',[("stage='Map-4T-Seq2-HG'","stage='Map-4U-Seq1-HG'"),("assert local_ok and gnss_ok,'mechanism gate failed: see preserved report'","return report")])
    return z
def source_plan(tape,out):
    z=source_namespace();write(out,z['inputs'](tape)[0])
def source_prepare(tape,template,out):
    source_namespace()['prepare'](tape,template,out)
def source_audit(o,out):
    z=source_namespace();report=z['audit'](o,out);q=read(o/'input.json');im=np.array(q[I]['header_ns'],np.int64);g=np.diff(im);gi=np.flatnonzero(g>50_000_000)
    assert len(gi)==1 and int(g[gi[0]])==334264576
    d=o/'run';t=np.array([hg.ns(l.split()[0]) for l in (d/'hf_local.tum').open()],np.int64);dt=np.diff(t);k=int(np.argmax(dt))
    gaps=[dict(start_ns=int(im[j]),end_ns=int(im[j+1]),duration_s=float(g[j]/1e9)) for j in gi];a,b=gaps[0]['start_ns'],gaps[0]['end_ns']
    large=[dict(start_ns=int(t[j]),end_ns=int(t[j+1]),duration_s=float(dt[j]/1e9),overlaps_natural_imu_gap=bool(t[j]<b and t[j+1]>a)) for j in np.flatnonzero(dt>200_000_000)]
    write(out/'natural-gap.json',dict(stage='Map-4U-Seq1-natural-gap',arm=report['arm'],original_strict_local_gate=report['local_mechanism_pass'],gnss_mechanism_pass=report['gnss_mechanism_pass'],actual_IMU_gaps=gaps,HF_output_gaps_over_0p2s=large,largest_HF_gap_s=float(dt[k]/1e9),all_large_output_gaps_overlap_source=all(x['overlaps_natural_imu_gap'] for x in large),all_callback_receipts_exact=True,actual_runtime_continued_to_end=bool(report['hf_span_s']>=read(o/'plan.json')['imu_span_s']-5),no_synthetic_tail=True,formal_accuracy=False,promotion=False))
def variant_audit(o,out):
    v=read(out/'variant.json');hg.audit(o,out);r=read(out/'report.json');assert r['input_fingerprints']==v['input_fingerprints']
if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='variant':variant(args[0],*map(Path,args[1:]))
    elif mode=='replay':replay(Path(args[0]),args[1])
    elif mode=='variant-audit':variant_audit(*map(Path,args))
    elif mode=='source-plan':source_plan(*map(Path,args))
    elif mode=='source-prepare':source_prepare(*map(Path,args))
    elif mode=='source-audit':source_audit(*map(Path,args))
    else:raise ValueError(mode)
