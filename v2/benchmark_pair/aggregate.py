"""Require every registered capability outcome. A block is not an accuracy pass."""
import argparse,json,pathlib
HERE=pathlib.Path(__file__).resolve().parent
def main(root):
    req=json.loads((HERE/'request.json').read_text())
    expected={'rtk-slam':'paired_evaluated','i2nav-robot':'paired_evaluated','msn-de':'blocked_paired_reference_export','fpv2':'blocked_unqualified'}
    actual={}
    for case in req['cases']:
        matches=list(root.glob(f'**/{case}/result.json'))
        if len(matches)!=1:raise ValueError('missing/ambiguous '+case)
        q=json.loads(matches[0].read_text())
        if q['dataset']!=case or q['experiment_id']!=req['experiment_id'] or q['status']!=expected[case] or q['promotion'] or q['native_rerun'] or q['algorithm_tuning']:raise ValueError('unexpected capability '+case)
        actual[case]=q
    out=dict(experiment_id=req['experiment_id'],framework_evidence_gate=True,paired_cases=[k for k,v in actual.items() if v['status']=='paired_evaluated'],blocked_cases={k:v['status'] for k,v in actual.items() if v['status']!='paired_evaluated'},cross_dataset_mean_or_rank=None,native_system_replay_qualified=False,all_datasets_paired=False,promotion=False,results=actual)
    (root/'summary.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    print('Qualified paired evidence:',out['paired_cases'],'Blocked:',out['blocked_cases'],flush=True)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=pathlib.Path,required=True);main(p.parse_args().root)
