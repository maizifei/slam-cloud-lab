"""Select only a diagnostic candidate for a subsequent live, held-out test."""
import sys
from pathlib import Path
from normal_model import read,write,PAIRS
from radius_eval import EXPECTED
def main(root,out):
    oracle=read(root/'oracle/report.json');hist={k:read(root/k/'report.json') for k in EXPECTED}
    assert oracle['same_scan_and_seed'] and oracle['reference_only_in_isolated_oracle'] and not oracle['hf_admission']
    for n,r in hist.items():
        assert r['history']==n and r['reference_absent'] and r['same_scan_and_seed'] and r['closed_loop_not_tested'] and not r['hf_admission']
        assert all((v['count'],v['baseline_accepted'])==EXPECTED[n] for v in r['groups'].values())
        if n in ('ack','hf','warmup'):assert r['map_sha256']==oracle['map_sha256']
    R={}
    for k in PAIRS:
        O=oracle['groups'][k];H={n:v['groups'][k] for n,v in hist.items()}
        assert all(x['lost']==0 and x['retained']==x['baseline_accepted'] for x in [*O.values(),*H.values()])
        o={n:x['added']>0 for n,x in O.items()}
        c={n:(H[n]['added']>=.10*H[n]['baseline_accepted'] and H[n]['candidate_geometric_outage_s']<=H[n]['baseline_geometric_outage_s']) for n in ('warmup','ack','hf')}
        R[k]=dict(oracle=O,histories=H,oracle_screen=o,D07_causal_screen=c,diagnostic_candidate=all(o.values()) and all(c.values()))
    r=sorted([k for k in R if R[k]['diagnostic_candidate']],key=lambda k:(min(R[k]['histories'][n]['added']/R[k]['histories'][n]['baseline_accepted'] for n in ('warmup','ack','hf')),min(x['added'] for x in R[k]['oracle'].values())),reverse=True)
    z=dict(stage='Map-4O-screen',candidates=R,next_diagnostic_candidate=r[0] if r else None,
        D03_D04_regression_not_held_out_truth=True,geometric_outage_not_graph_outage=True,live_deadline_and_HF_admission_not_tested=True,
        cross_dataset_formal_accuracy_not_established=True,formal_accuracy=False,promotion=False)
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',z);print(z)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
