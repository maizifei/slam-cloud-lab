"""Capability-only benchmark preview, independent of providers and estimator code.

Preview eligibility is not execution authorization or promotion. Case evidence is
supplied by dataset-specific audit adapters; an unknown capability is false.
"""
from pathlib import Path
import argparse,json
REQUIREMENTS={
    'lio_runtime':('normalized','lio_runtime'),
    'conditional_position_diagnostic':('normalized','lio_runtime','conditional_reference'),
    'lio_accuracy':('normalized','lio_runtime','clock_qualified','independent_reference'),
    'A_lio_gnss_hf':('normalized','lio_runtime','clock_qualified','independent_reference','gnss_qualified','fusion_a_qualified'),
    'B_lio_map_hf':('normalized','lio_runtime','clock_qualified','independent_reference','prior_map_qualified','fusion_b_qualified'),
    'C_lio_map_gnss_hf':('normalized','lio_runtime','clock_qualified','independent_reference','gnss_qualified','prior_map_qualified','map_enu_qualified','fusion_c_qualified'),
}
def preview(cases,profile):
    if profile not in REQUIREMENTS:raise ValueError('unknown benchmark profile')
    ids=[(x['dataset'],x['sequence']) for x in cases]
    if len(set(ids))!=len(ids):raise ValueError('duplicate dataset/sequence')
    rows=[]
    for case in sorted(cases,key=lambda c:(c['dataset'],c['sequence'])):
        flags=case['capabilities']
        if any(type(v) is not bool for v in flags.values()):raise ValueError('non-boolean capability')
        missing=[k for k in REQUIREMENTS[profile] if flags.get(k) is not True]
        rows.append(dict(dataset=case['dataset'],sequence=case['sequence'],contract_key=case['contract_key'],preview_eligible=not missing,missing_capabilities=missing,executable=False))
    return dict(profile=profile,required=list(REQUIREMENTS[profile]),candidates=rows,eligible_count=sum(x['preview_eligible'] for x in rows),execution_authorized=False,promotion=False)
def main():
    p=argparse.ArgumentParser();p.add_argument('--registry',type=Path,required=True);p.add_argument('--profile',choices=REQUIREMENTS,required=True);x=p.parse_args()
    d=json.loads(x.registry.read_text());print(json.dumps(preview(d['cases'],x.profile),indent=2))
if __name__=='__main__':main()
