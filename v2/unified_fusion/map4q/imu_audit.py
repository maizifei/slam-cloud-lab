"""Verify normalized D07 CDR numeric fields used by HF and physically sanity-check
accelerometer scale from static proxies. No calibration claim; original raw
source is not in these inputs. The declared g->SI remains a hypothesis."""
import json,sqlite3,struct,sys,hashlib
from pathlib import Path
import numpy as np,yaml
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map1c3b2'))
import plan
sys.path.insert(0,str(U/'map4o'))
from normal_model import read,write,sha
def decode(b):
    assert b[:4]==b'\x00\x01\x00\x00'
    sec,nano,ln=struct.unpack_from('<iII',b,4);assert 0<=nano<1e9 and ln>0 and b[16+ln-1]==0
    pos=4+((16+ln-4+7)//8)*8;assert len(b)==pos+37*8
    x=np.frombuffer(b,dtype='<f8',count=37,offset=pos);assert np.isfinite(x).all()
    return sec*1_000_000_000+nano,b[16:16+ln-1].decode(),x[13:16].copy(),x[25:28].copy(),b[pos:]
def stats(a):
    return dict(n=len(a),p05=float(np.percentile(a,5)),p50=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(max(a))) if len(a) else None
def main(H,shared,out):
    r=read(H/'query-report.json');assert r['normalization']['imu_scale']==9.80665 and not r['normalization']['calibration_verified']
    q=read(shared/'bag-input.json');manifest=read(shared/'M-SHARED.json');assert plan.compact(q)==manifest['topics']
    assert plan.fingerprint(plan.rows(shared/'bag'))==q
    raw=H/'normalized-imu.sqlite';t=[];gy=[];acc=[]
    with sqlite3.connect(raw.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        source=c.execute('select stamp_ns,bag_ns,frame,data from packets order by seq')
        bag=(z for z in plan.rows(shared/'bag') if z[0]=='/livox/imu')
        for (stamp,delivery,frame,data),(_,bagtime,b) in zip(source,bag,strict=True):
            a,f,w,g,payload=decode(b);sa,sf,sw,sg,src_payload=decode(data)
            assert sa==a==stamp and sf==frame=='livox_frame' and f=='imu' and delivery==bagtime and payload==src_payload
            t.append(a);gy.append(w);acc.append(g)
    t=np.array(t,dtype=np.int64);assert len(t)==164451 and t.tolist()==q['/livox/imu']['header_ns']
    g=np.linalg.norm(np.asarray(acc),axis=1);w=np.linalg.norm(np.asarray(gy),axis=1);witness=[]
    # static proxy selection uses only measured gyro RMS and accel norm std;
    # it does not select based on closeness to g. Candidate non-overlapping 2s windows.
    for a in range(int(t[0]),int(t[-1])-2_000_000_000,2_000_000_000):
        i,j=np.searchsorted(t,[a,a+2_000_000_000])
        if j-i<350:continue
        s=float(np.std(g[i:j]));wr=float(np.sqrt(np.mean(w[i:j]**2)))
        if wr<=.02 and s<=.12:witness.append(dict(start_ns=a,n=int(j-i),gyro_rms_rad_s=wr,acc_norm_mean_m_s2=float(np.mean(g[i:j])),acc_norm_std_m_s2=s))
    norm=[x['acc_norm_mean_m_s2'] for x in witness]
    out.mkdir(parents=True,exist_ok=True);write(out/'static-proxy-windows.json',witness)
    z=dict(stage='Map-4Q-D07-IMU-unit-sanity',input_count=len(t),all_37_numeric_double_fields_byte_exact_normalized_to_M=True,source_and_delivery_stamps_exact=True,frame_id_remapped_livox_frame_to_imu=True,whole_CDR_not_equal_due_to_frame_label=True,normalized_imu_sha256=sha(raw),
       declared_g_to_SI=9.80665,accel_norm_m_s2=stats(g),gyro_norm_rad_s=stats(w),gap_ms=stats(np.diff(t)/1e6),
       stationary_proxy_windows=len(norm),stationary_proxy_accel_norm_mean_m_s2=stats(norm),stationary_proxy_implied_raw_g_norm=stats(np.asarray(norm)/9.80665),
       stationary_proxy_not_independent_ground_truth=True,raw_original_CDR_not_in_input=True,no_independent_physical_calibration=True,
       physical_scale_sanity_only=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',z);print(json.dumps(z,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
