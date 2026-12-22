"""C2 fallback: restore normalized artifact/cache or rebuild exact historical payload.
Reuse old runner verification/recovery semantics without mislabelling a cold rebuild.
"""
import argparse,pathlib,sys
HERE=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'runner'))
import i2nav
from native import read,write,require,digest,case,verify,publish,restore,check_input
def run(mode):
    plan=i2nav.resolve(read(HERE.parents[1]/'runner/i2nav-retry.json'))
    root=pathlib.Path.cwd();bundle=root/'dataset-work/bundle';store=root/'runner-store';view=root/'runner-input';out=root/'evidence/i2nav-b2'
    if mode in ('artifact','cache'):
        i2nav.recover(plan,bundle,store,view,out,mode);return
    spec=case('i2nav-robot','building00');m=verify(spec,bundle);i2nav.check_identity(plan,m)
    source=read(bundle/'source-receipt.json')
    require(source['provider']=='onedrive-rclone' and (source.get('recovery')=='reduced' if mode=='reduced' else source.get('recovery') is None),'rebuild source receipt')
    publish(spec,bundle,store);public=restore(spec,store,view);check_input(view)
    dest=store/spec['contract_key'];c=read(dest/'conversion.json');inv=public['topic_inventory']
    require(c['start_ns']==min(v['first_record_ns'] for v in inv.values()) and c['end_ns']==max(v['last_record_ns'] for v in inv.values())+1,'timing projection')
    require(c['counts']=={k:v['count'] for k,v in inv.items()},'conversion count')
    write(out/'cache-receipt.json',dict(experiment_id='V2-P2-09-C2-A',contract_key=spec['contract_key'],scope='exact historical payload reconstruction then local CAS',source=mode,source_receipt_sha256=digest(dest/'source-receipt.json'),manifest_sha256=digest(dest/'bundle-manifest.json'),local_publish=True,warm_restore=True,verified_payload=True,historical_payload_equal=True,provider_called_on_restore=False,provider_called_before_restore=(mode=='onedrive'),reference_excluded=True))
    write(out/'input-manifest.json',public)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--mode',choices=['artifact','cache','reduced','onedrive'],required=True);run(p.parse_args().mode)
