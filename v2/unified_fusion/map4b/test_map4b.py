"""Synthetic contract tests only (not dataset/native replay)."""
import struct,sys
from pathlib import Path
import numpy as np
from capture import patch
from source_inspect import PT,custom_cdr,filtered_end
from audit import pose,body
def main(driver):
    compile(patch(driver.read_text()),'instrumented','exec')
    a=np.zeros(7,dtype=PT);a['offset']=np.arange(7)*100;a['x']=3.;a['tag'][6]=0x20
    s,n,tb=1700000000,123456789,1700000000123456789
    f=b'livox_frame\0';b=b'\0\1\0\0'+struct.pack('<iII',s,n,len(f))+f
    b+=b'\0'*((-(len(b)-4))%8);b+=struct.pack('<QIB3sI',tb,len(a),0,b'\0'*3,len(a))+a.tobytes()[:-1]
    ss,nn,tt,c=custom_cdr(b);assert np.array_equal(a,c) and (ss,nn,tt)==(s,n,tb)
    end,count=filtered_end(ss,nn,c);assert count==2 and abs(end-(s*10**9+n+300))<1000
    T=pose([2.,3.,4.,0,0,.7071067811865475,.7071067811865476]);x=np.array([[1.,2.,3.],[4.,5.,6.]])
    assert np.max(abs(body(x@T[:3,:3].T+T[:3,3],T)-x))<1e-12
    try:custom_cdr(b[:-100])
    except AssertionError:pass
    else:raise AssertionError('truncated CDR accepted')
    print('instrumentation compilation, synthetic CustomMsg exact decode, tag/range, truncated rejection and transform roundtrip passed')
if __name__=='__main__':main(Path(sys.argv[1]))
