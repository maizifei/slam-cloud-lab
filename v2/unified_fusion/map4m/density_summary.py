"""Rank representation candidates for subsequent diagnostic replay only."""
import json,sys
from pathlib import Path
def main(root,out):
    out.mkdir(parents=True,exist_ok=True);A={}
    for v in ('v05','raw'):
        o=json.loads((root/f'oracle-{v}'/'density-report.json').read_text());c=json.loads((root/f'causal-{v}'/'density-report.json').read_text())
        assert o['representation']==c['representation']==v and not o['promotion'] and not c['promotion'] and o['identical_epochs_and_reference_hypotheses'] and c['source_scans_and_causal_seeds_exact']
        guards={k:g['candidate_accepted']>g['baseline_accepted'] and g['retained']>=.9*g['baseline_accepted'] for k,g in o['groups'].items()}
        screen=all(guards.values()) and c['candidate_accepted']>c['baseline_accepted'] and c['retained']>=.9*c['baseline_accepted'] and c['retained_pose_disagreement_count']==0
        A[v]=dict(oracle=o['groups'],causal=c,diagnostic_replay_candidate=screen)
    ranked=sorted([v for v in A if A[v]['diagnostic_replay_candidate']],key=lambda v:A[v]['causal']['candidate_coverage'],reverse=True)
    r=dict(stage='Map-4M-density-summary',variants=A,next_diagnostic_candidate=ranked[0] if ranked else None,closed_loop_and_held_out_validation_required=True,formal_accuracy=False,promotion=False)
    (out/'report.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
