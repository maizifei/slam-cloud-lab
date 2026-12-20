"""Plan, acquire, normalize and verify are separate invocations, usable outside Actions."""
import argparse
import os
from common import *
from providers import acquire
from normalizers import valid_i2nav,valid_reduced
from bundle import normalize,verify

def main():
    p=argparse.ArgumentParser()
    p.add_argument('action',choices=['plan','acquire','recover-check','normalize','verify'])
    p.add_argument('--request',default=str(HERE/'request.json'))
    p.add_argument('--dataset');p.add_argument('--sequence')
    p.add_argument('--bundle',default='bundle');p.add_argument('--evidence',default='data-evidence')
    p.add_argument('--recovery',choices=['normalized','reduced'])
    q=p.parse_args()
    if q.action=='plan':
        resolved=plan(read(q.request));write(P(q.evidence)/'resolved-plan.json',resolved)
        print(json.dumps(resolved,indent=2))
        if 'GITHUB_OUTPUT' in os.environ:
            with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('matrix='+json.dumps({'include':resolved['cases']},separators=(',',':'))+'\n')
        return
    spec=case(q.dataset,q.sequence)
    if q.action=='acquire':acquire(spec);return
    if q.action=='recover-check':
        require(spec['provider']=='onedrive-rclone','legacy recovery not supported for this provider')
        if q.recovery=='normalized':valid_i2nav(spec)
        elif q.recovery=='reduced':valid_reduced(spec)
        else:raise ValueError('recovery mode required')
        write('source-receipt.json',dict(dataset=q.dataset,sequence=q.sequence,provider=spec['provider'],recovery=q.recovery,source_manifest_hashfiles_sha256=spec['source']['source_manifest_hashfiles_sha256'],verification='frozen source manifest and local payload SHA256 validated; not a new raw download'))
        return
    if q.action=='normalize':m=normalize(spec,q.bundle)
    else:m=verify(spec,q.bundle)
    e=P(q.evidence);e.mkdir(parents=True,exist_ok=True)
    for dst,src in [('bundle-manifest.json','bundle-manifest.json'),('source-receipt.json','source-receipt.json'),('calibration.json','calibration.json'),('conversion.json','conversion.json')]:shutil.copyfile(P(q.bundle)/src,e/dst)
    write(e/'comparison.json',dict(dataset=q.dataset,sequence=q.sequence,contract_key=spec['contract_key'],bundle_pass=True,topic_counts={x:v['count'] for x,v in m['topic_inventory'].items()},input_reference_isolation=True,algorithm_build=False,promotion=False))
    print(json.dumps(read(e/'comparison.json'),indent=2))
if __name__=='__main__':main()
