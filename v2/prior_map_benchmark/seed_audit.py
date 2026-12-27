"""Cross-platform diagnostic. Recheck the native shift and angle using regenerated seeds."""
from score import pose, Path, sys, read, digest, MODES, rows, json, np, R
from prepare import prepare
from tempfile import TemporaryDirectory
def witness(raw,native,results,tape):
    prepare(raw,tape)
    rec=read(native/'rep1/receipt.json')
    meta=read(tape/'identity.json')
    assert rec['input_digests']==meta['input_digests'] and rec['map_sha256']==meta['map_sha256']
    err=[]
    for kind,suffix in [('nominal',''),('perturbed','-stress')]:
        seeds={}
        for line in (tape/(kind+'.txt')).read_text().splitlines():
            case,t,p,*vals=line.split()
            seeds[(case,t)]=pose(np.array(vals,dtype=float))
        for m in MODES:
            f=native/'rep1'/(m+suffix+'.csv')
            data=rows(f)
            assert len(data)==len(seeds)
            record=next(x for x in rec['methods'] if x['mode']==m)
            if suffix:record=record['stress']
            assert digest(f)==record['csv_sha256']
            for row in data:
                x=seeds[(row['case_id'],row['ns'])]
                y=pose(np.array([float(row[k]) for k in 'x y z qx qy qz qw'.split()]))
                dist=np.linalg.norm(y[:3,3]-x[:3,3])
                angle=np.rad2deg(R.from_matrix(x[:3,:3].T@y[:3,:3]).magnitude())
                err.append([abs(dist-float(row['shift_m'])),abs(angle-float(row['angle_deg']))])
    e=np.max(err,axis=0)
    result=dict(source_seed_hash=rec['seed_digest'],regenerated_seed_hash=meta['seed_digest'],
        same_text=rec['seed_digest']==meta['seed_digest'],checks=len(err),max_abs_shift_difference_m=float(e[0]),
        max_abs_angle_difference_deg=float(e[1]),purpose='scalar agreement only, no proof of bitwise pose equality')
    print(result)
    assert len(err)==6*(566+128) and e[0]<1e-8 and e[1]<1e-7
    (results/'seed_witness.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':
    with TemporaryDirectory() as tmp:witness(*map(Path,sys.argv[1:4]),Path(tmp))
