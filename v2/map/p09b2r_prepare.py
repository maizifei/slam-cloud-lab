"""Reuse successful immutable B2 preflight artifacts. Native and frozen performance input remain separate."""
import argparse,pathlib,zipfile
from c0b3c2_prepare import get,sha,require,write
from p08_prepare import check_manifest,read
from p09b_runtime import manifest
HERE=pathlib.Path(__file__).resolve().parent
def main(cache,out):
    req=read(HERE/'p09b2r-request.json');out.mkdir(parents=True,exist_ok=True);cache.mkdir(parents=True,exist_ok=True)
    for k in ('base','query','full','light','frozen-query','preflight'):
        target=out/k;target.mkdir(exist_ok=True)
        with zipfile.ZipFile(get(req[k],cache)) as z:z.extractall(target)
    base=check_manifest(out/'base');old=read(out/'preflight/preflight.json')
    require(base==old['base_manifest'] and old['b1_gates_pass'] and not old['precomputed_seeds_in_native_fixture'],'successful B2 base preflight immutable')
    q=read(out/'query/jobs.json');f=read(out/'frozen-query/jobs.json')
    require(not q['query_truth_read'] and not q['precomputed_seeds_included'] and len(q['jobs'])==len(f['jobs'])==old['clouds']==566,'source-only native fixture')
    for j,k in zip(q['jobs'],f['jobs']):
        require(set(j)=={'source_ns','release_ns','scan','scan_sha256'} and all(k[a]==b for a,b in j.items()),'identical B1/B2 scan metadata')
        for root in ('query','frozen-query'):
            require(sha((out/root/'scans'/j['scan']).read_bytes())==j['scan_sha256'],'actual unchanged scan')
    for mode in ('full','light'):
        m=manifest(out/mode,mode)
        require(m['map_sha256']==old['map_identity']['map_sha256'] and read(out/mode/'georef.json')==read(out/'query/georef.json')==old['map_identity'],'independent map geo identity')
    with zipfile.ZipFile(get(req['performance'],cache)) as z:
        import json
        p=json.loads(z.read('same-runner-comparison.json'))
        require(p==read(HERE/'p09b2-same-runner-result.json') and p['same_runner'],'previous successful actual performance persistent')
    write(out/'receipt.json',dict(experiment_id=req['experiment_id'],reused_successful_B2_preflight=True,precomputed_seeds_in_native_fixture=False,clouds=566,base_manifest=base,performance_reused_as_evidence=True,promotion=False))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('cache','out'):p.add_argument('--'+k,type=pathlib.Path,required=True)
    a=p.parse_args();main(a.cache,a.out)
