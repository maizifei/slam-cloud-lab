#!/usr/bin/env python3
"""Reacquire only the five immutable Mag4D map/reference files; no query fitting."""
import csv,hashlib,json,os,pathlib,sys,tempfile

HERE=pathlib.Path(__file__).parent
def write(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def main(history,out):
    p=history/'v2/data/mag4d/reference-map-lock.json'
    assert p.read_bytes()==(HERE/'mag4d-reference-lock.json').read_bytes()
    l=json.loads(p.read_text())
    assert l['source']==dict(provider='gdrive-rclone',remote='gdrive',dataset_directory='IROS26_Mag4D')
    assert len(l['files'])==5 and sum(x['bytes'] for x in l['files'])<64*1024**2
    sys.path.insert(0,str(history/'v2/data/plugins'))
    import gdrive
    receipt=dict(stage='Map-0-C',files=[],ply={},pose_csv={},provider_sha256=hashlib.sha256(pathlib.Path(gdrive.__file__).read_bytes()).hexdigest(),
                 asset_pass=False,independent_map_query_verified=False,reference_independence_verified=False,
                 map_enu_verified=False,formal_accuracy_admitted=False,promotion=False)
    def progress(rows):
        receipt['files']=list(rows);write(out,receipt)
    try:
        with tempfile.TemporaryDirectory(prefix='mag4d-map0-') as d:
            paths=gdrive.acquire(l['source'],l['files'],pathlib.Path(d)/'download',os.environ.pop('RCLONE_SECRET',''),progress)
            for name,f in paths.items():
                if name.endswith('.ply'):
                    with f.open('rb') as r:
                        assert r.readline().strip()==b'ply'
                        h=[]
                        while True:
                            b=r.readline()
                            assert b and len(b)<4096 and len(h)<2000
                            line=b.decode('ascii').strip()
                            if line=='end_header':break
                            h.append(line)
                        vertex=[int(s.split()[2]) for s in h if s.startswith('element vertex ')]
                        fmt=[s.split()[1] for s in h if s.startswith('format ')]
                        assert len(vertex)==len(fmt)==1 and vertex[0]>0
                        receipt['ply'][name]=dict(format=fmt[0],vertex_count=vertex[0],header_bytes=r.tell())
                elif name.endswith('.csv'):
                    with f.open() as r:
                        rows=csv.reader(r);first=next(rows);n=sum(1 for row in rows if row)
                    # No assumption about timestamp units, coordinate axes or ground-truth independence.
                    receipt['pose_csv'][name]=dict(first_row_field_count=len(first),subsequent_nonempty_rows=n)
            assert len(receipt['ply'])==len(receipt['pose_csv'])==2
            receipt['asset_pass']=True
    finally:write(out,receipt)
    assert receipt['asset_pass']
if __name__=='__main__':main(pathlib.Path(sys.argv[1]).resolve(),pathlib.Path(sys.argv[2]))
