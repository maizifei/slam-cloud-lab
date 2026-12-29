"""Small deterministic crop and timestamp comparison regressions."""
import tempfile
from pathlib import Path
import numpy as np
from spatial_geometry import CASES,prepare,verify,tile_rows,tile_class,pcd_bytes,read_pcd,sha
from trajectory import compare
def run():
    with tempfile.TemporaryDirectory() as d:
        o=Path(d)
        x=np.random.default_rng(3).uniform(-55,55,(12000,4)).astype('<f4')
        (o/'map.pcd').write_bytes(pcd_bytes(['x','y','z','intensity'],x));h=sha(o/'map.pcd')
        prior=set(range(len(x)))
        for case,k in CASES.items():
            r=prepare(o,case,h);assert verify(o,h,case)==r
            _,a=read_pcd(o/'retained-map.pcd');keep=tile_class(tile_rows(x))<k
            assert np.array_equal(a,x[keep])
            now=set(np.flatnonzero(keep));assert (now==prior if case=='tiles-100' else now<prior);prior=now
    t=np.arange(12000,dtype=np.int64)*50_000_000+1_760_000_000_000_000_000
    t1=t+5_000_000
    def vals(ts):
        z=np.zeros((len(ts),7));z[:,0]=(ts-t[0])/1e9;z[:,6]=1.;return z
    a=(t,vals(t));b=(t1,vals(t1))
    q=compare(a,b,np.eye(4),np.eye(4),[0,0,0],[])
    assert q['exact_count']==0 and q['interpolated_count']==11999 and q['uncompared_base_outside_candidate']==1
    assert q['whole_fixed_map_position_difference_m']['max']<1e-10
    try:compare(a,(t1[np.arange(len(t1))!=500],vals(t1)[np.arange(len(t1))!=500]),np.eye(4),np.eye(4),[0,0,0],[])
    except AssertionError:pass
    else:raise AssertionError('oversized bracket accepted')
    print('Map-3-C synthetic nested retention and bounded-time comparison self-test PASS')
if __name__=='__main__':run()
