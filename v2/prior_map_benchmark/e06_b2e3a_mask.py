"""D04 deterministic partial scan observations. No pose/map/reference input."""
import csv,hashlib,json,os,struct
from pathlib import Path
import numpy as np

STAGE='E06-B2-E3-A'
PROFILES=('CONTROL','DENSITY50','DENSITY25','FOV180','FOV90')
START_S,END_S=10,40
COLS=['stamp_ns','bag_ns','raw_cdr_sha256','source_points','kept_points','source_valid','kept_valid','raw_min_t','raw_max_t','valid_min_t','valid_max_t','extra_anchor_count','in_window','source_records_sha256','selected_records_sha256','selected_indices_sha256']

def window(seed,stamp):return seed+START_S*10**9<=stamp<seed+END_S*10**9
def sha(data):return hashlib.sha256(data).hexdigest()

def select(msg,stamp,mode):
    """Return original record bytes subset (in input order), index selection, point timing witness."""
    assert mode in PROFILES and not msg.is_bigendian and int(msg.height)==1
    n=int(msg.width);step=int(msg.point_step)
    assert n>0 and msg.row_step==n*step
    raw=np.frombuffer(msg.data,dtype=np.uint8);assert len(raw)==n*step
    records=raw.reshape(n,step)
    fields={f.name:f for f in msg.fields}
    for k,d in [('x',7),('y',7),('z',7),('intensity',7),('t',6)]:
        assert fields[k].datatype==d and fields[k].count==1 and 0<=fields[k].offset<=step-4
    a=np.frombuffer(msg.data,dtype=np.dtype({'names':['x','y','z','intensity','t'],'formats':['<f4']*4+['<u4'],'offsets':[fields[k].offset for k in ('x','y','z','intensity','t')],'itemsize':step}),count=n)
    t=a['t'];valid=np.isfinite(a['x'])&np.isfinite(a['y'])&np.isfinite(a['z'])&np.isfinite(a['intensity'])
    iv=np.flatnonzero(valid);assert iv.size and int(t.max())<10**9
    anchors=np.unique([int(np.argmin(t)),int(np.argmax(t)),int(iv[np.argmin(t[iv])]),int(iv[np.argmax(t[iv])])])
    if mode=='CONTROL':keep=np.ones(n,dtype=bool)
    elif mode.startswith('DENSITY'):
        # SplitMix64-based deterministic nested sampling, varying by original stamp.
        h=np.arange(n,dtype=np.uint64)^np.uint64(stamp)
        h=(h^(h>>np.uint64(30)))*np.uint64(0xbf58476d1ce4e5b9)
        h=(h^(h>>np.uint64(27)))*np.uint64(0x94d049bb133111eb)
        h=h^(h>>np.uint64(31))
        keep=(h&np.uint64(3))<(2 if mode=='DENSITY50' else 1)
    elif mode=='FOV180':keep=valid&(a['x']>=0)
    else:keep=valid&(a['x']>=np.abs(a['y']))
    extra=int((~keep[anchors]).sum());keep[anchors]=True
    idx=np.flatnonzero(keep).astype('<u8');chosen=records[keep].tobytes()
    selvalid=keep&valid;assert selvalid.any()
    assert t[keep].min()==t.min() and t[keep].max()==t.max()
    assert t[selvalid].min()==t[valid].min() and t[selvalid].max()==t[valid].max()
    info=dict(source_points=n,kept_points=len(idx),source_valid=int(valid.sum()),kept_valid=int(selvalid.sum()),
              raw_min_t=int(t.min()),raw_max_t=int(t.max()),valid_min_t=int(t[valid].min()),valid_max_t=int(t[valid].max()),
              extra_anchor_count=extra,source_records_sha256=sha(raw),selected_records_sha256=sha(chosen),selected_indices_sha256=sha(idx.tobytes()))
    return chosen,idx,info

class Mask:
    def __init__(self,ds,seed,out):
        self.profile=os.getenv('E06_SCAN_MASK_PROFILE','');self.seed=seed;self.out=Path(out)
        self.rows=[];self.imu=hashlib.sha256();self.imu_count=0
        if self.profile:
            assert ds=='D04' and self.profile in PROFILES and os.getenv('E06_SEED_PROFILE')=='EXACT' and not os.getenv('E06_SCAN_GAP_PROFILE')
    @property
    def active(self):return bool(self.profile)
    def observe_imu(self,stamp,bag,data):
        if self.active:
            self.imu.update(struct.pack('<qq',stamp,bag)+hashlib.sha256(data).digest());self.imu_count+=1
    def process(self,msg,stamp,bag,data):
        assert self.active and msg.header.frame_id=='livox_frame'
        assert int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)==stamp
        inside=window(self.seed,stamp);mode=self.profile if inside else 'CONTROL'
        chosen,idx,info=select(msg,stamp,mode);changed=info['kept_points']<info['source_points']
        if changed:
            msg.width=len(idx);msg.row_step=int(msg.point_step)*len(idx)
            msg.data=np.frombuffer(chosen,dtype=np.uint8).copy() if isinstance(msg.data,np.ndarray) else chosen
            assert bytes(msg.data)==chosen and int(msg.width)*int(msg.point_step)==len(chosen)
        self.rows.append(dict(stamp_ns=stamp,bag_ns=bag,raw_cdr_sha256=sha(data),in_window=int(inside),**info))
        return msg,changed
    def finish(self):
        p=self.out/'mask-cloud-witness.csv'
        with p.open('w') as f:
            w=csv.DictWriter(f,fieldnames=COLS);w.writeheader();w.writerows(self.rows)
        active=[r for r in self.rows if r['in_window']]
        result=dict(stage=STAGE,profile=self.profile,seed_stamp_ns=self.seed,mask_start_ns=self.seed+START_S*10**9,mask_end_ns=self.seed+END_S*10**9,
                    source_cloud_count=len(self.rows),mask_window_cloud_count=len(active),window_source_points=sum(r['source_points'] for r in active),
                    window_kept_points=sum(r['kept_points'] for r in active),window_source_valid=sum(r['source_valid'] for r in active),
                    window_kept_valid=sum(r['kept_valid'] for r in active),window_extra_anchor_count=sum(r['extra_anchor_count'] for r in active),
                    imu_raw_count=self.imu_count,imu_raw_stream_sha256=self.imu.hexdigest(),cloud_witness_sha256=sha(p.read_bytes()),
                    policy='fixed input-only mask in LiDAR frame, preserve original point records and order, header and raw/valid time extrema via at most four original anchor points; full scan outside window; no reseed',formal_accuracy=False,promotion=False)
        (self.out/'mask-intervention.json').write_text(json.dumps(result,indent=2)+'\n')
        return result
