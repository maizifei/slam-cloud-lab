"""Require concordant improvement on both causal seed histories and oracle frames."""
import json,sys
from pathlib import Path
def read(p):return json.loads(p.read_text())
def main(root,out):
    out.mkdir(parents=True,exist_ok=True);R={}
    for v in ('v05','raw'):
        o=read(root/f'oracle-{v}'/'density-report.json');C={n:read(root/f'causal-{n}-{v}'/'density-report.json') for n in ('warmup','full')}
        assert o['representation']==v and o['identical_epochs_and_reference_hypotheses'] and not o['promotion']
        assert all(c['representation']==v and c['source_scans_and_causal_seeds_exact'] and not c['promotion'] and not c['hf_admission'] for c in C.values())
        assert C['warmup']['baseline_accepted']==192 and C['full']['baseline_accepted']==273
        g={k:x['candidate_accepted']>x['baseline_accepted'] and x['retained']>=.9*x['baseline_accepted'] for k,x in o['groups'].items()}
        c={k:x['candidate_accepted']>x['baseline_accepted'] and x['retained']>=.9*x['baseline_accepted'] and x['retained_pose_disagreement_count']==0 for k,x in C.items()}
        R[v]=dict(oracle=o['groups'],causal=C,oracle_screen=g,causal_screen=c,diagnostic_candidate=all(g.values()) and all(c.values()))
    ranking=sorted([v for v in R if R[v]['diagnostic_candidate']],key=lambda v:min(x['candidate_coverage'] for x in R[v]['causal'].values()),reverse=True)
    z=dict(stage='Map-4N-D07-density-summary',variants=R,next_diagnostic_candidate=ranking[0] if ranking else None,both_causal_histories_required=True,
        not_closed_loop_or_held_out_accuracy=True,formal_accuracy=False,promotion=False)
    (out/'report.json').write_text(json.dumps(z,indent=2)+'\n');print(json.dumps(z,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
