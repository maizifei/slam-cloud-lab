"""Lock B2 qualification and raw evidence, reuse only previously verified sensor tape."""
import argparse,os,pathlib,subprocess,zipfile
from c0a_prepare import read,write,digest,archive,member
from map_bridge_gate import require
HERE=pathlib.Path(__file__).resolve().parent
REQ=HERE/'a2c0b3-request.json'
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--fixture',type=pathlib.Path,required=True);ap.add_argument('--prior',type=pathlib.Path,required=True);ap.add_argument('--compact',type=pathlib.Path);ap.add_argument('--raw',type=pathlib.Path);a=ap.parse_args()
    r=read(REQ);a.prior.mkdir(parents=True,exist_ok=True)
    def get(key,override):
        spec=r[key]
        if override:return override
        p=a.prior/(key+'.zip')
        with p.open('wb') as f:subprocess.run(['gh','api',f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{spec['id']}/zip"],stdout=f,check=True)
        return p
    with archive(r['b2_compact'],get('b2_compact',a.compact)) as c,archive(r['b2_raw'],get('b2_raw',a.raw)) as z:
        q=member(c,'qualification.json');s=member(c,'source-receipt.json')
        require(q==member(z,'qualification.json') and s==member(z,'source-receipt.json'),'compact/raw mismatch')
        require(digest(q)==r['b2_qualification_sha256'] and digest(s)==r['b2_source_receipt_sha256'],'B2 receipt SHA')
        import json
        qq=json.loads(q);ss=json.loads(s)
        require(qq['diagnostic_pass'] and qq['native_factor_delivery_pass'] and not qq['promotion'] and not qq['independent_ground_truth'],'B2 gate')
        source=a.fixture/'source-receipt.json'
        require(digest(source.read_bytes())==digest(s),'actual rerun input differs from B2')
        (a.prior/'qualification.json').write_bytes(q);(a.prior/'source-receipt.json').write_bytes(s)
        for arm in r['arms']:
            d=a.prior/arm;d.mkdir(exist_ok=True)
            for f in ('propagated.csv','optimized.csv','dispatch.csv'):
                (d/f).write_bytes(member(z,arm+'/'+f))
        ss['experiment_id']=r['experiment_id'];ss['request']['experiment_id']=r['experiment_id'];ss['request']['arms']={k:ss['request']['arms'][k] for k in r['arms']};ss['prior_b2_qualification_sha256']=digest(q);ss['prior_b2_source_receipt_sha256']=digest(s);ss['ros_transport_replay']=True
        write(source,ss)
        print('B2 receipts and actual fixture verified',flush=True)
if __name__=='__main__':main()
