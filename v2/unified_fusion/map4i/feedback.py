"""Causal diagnostic read of the frozen adapter's *flushed live* output files.
A seed never uses a reference trajectory, future HF epoch, future LIO epoch, or
an unacknowledged map publication. File tail is a mechanism probe, not a ROS
production feedback interface. No change to estimator/runtime.
"""
from pathlib import Path
from bisect import bisect_right
import csv,hashlib,time
from decimal import Decimal
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
MAX_HF_AGE_NS=150_000_000
MAX_LIO_BRACKET_NS=200_000_000
ACK_ACTIVE_NS=3_000_000_000
def ns(x):return int(Decimal(str(x))*1_000_000_000)
def sha_line(x):return hashlib.sha256(x.encode()).hexdigest()
def mat(vals):
    v=np.array(vals,float);assert v.shape==(7,) and np.isfinite(v).all() and abs(np.linalg.norm(v[3:])-1)<1e-6
    T=np.eye(4);T[:3,3]=v[:3];T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();return T
def row_pose(x):return mat([x[k] for k in ('tx','ty','tz','qx','qy','qz','qw')])
def interp(t,lo,hi,L0,L1):
    if lo==hi:assert lo==t;return L0.copy()
    assert lo<=t<=hi and hi-lo<=MAX_LIO_BRACKET_NS
    f=(t-lo)/(hi-lo);T=np.eye(4);T[:3,3]=(1-f)*L0[:3,3]+f*L1[:3,3]
    T[:3,:3]=Slerp([0,1],Rotation.from_matrix([L0[:3,:3],L1[:3,:3]]))([f]).as_matrix()[0];return T
class Tail:
    def __init__(self,path):self.path=path;self.offset=0
    def read(self):
        if not self.path.exists():return []
        with self.path.open('rb') as f:
            assert self.path.stat().st_size>=self.offset
            f.seek(self.offset);b=f.read();n=b.rfind(b'\n')+1
            self.offset+=n
        return b[:n].decode().splitlines()
class Feedback:
    def __init__(self,d,boot,A,mode):
        assert mode in ('hf-always','ack-then-hf')
        self.mode=mode;self.boot=boot;self.A=A;self.lio={};self.lt=[];self.hf={};self.ht=[]
        self.hft=Tail(d/'hf_local.tum');self.at=Tail(d/'map_prior_anchor.csv');self.dt=Tail(d/'map_prior_decisions.csv')
        self.anchor=None;self.anchor_state=None;self.anchors=[];self.decisions=[];self.published={};self.acks=[]
        self.ah=None;self.dh=None
    def onlio(self,t,L,received):
        assert not self.lt or t>self.lt[-1]
        self.lt.append(t);self.lio[t]=(L,received)
    def publish(self,t,T,L,now):
        assert t in self.lio and t not in self.published
        self.published[t]=(T,L,now)
    def update(self,now):
        lines=self.hft.read();now=time.monotonic_ns()
        for line in lines:
            a=line.split();assert len(a)==8;t=ns(a[0]);assert not self.ht or t>self.ht[-1]
            self.ht.append(t);self.hf[t]=(mat(a[1:]),sha_line(line),now)
        lines=self.at.read();now=time.monotonic_ns()
        for line in lines:
            if self.ah is None:self.ah=next(csv.reader([line]));assert self.ah[0]=='event';continue
            x=dict(zip(self.ah,next(csv.reader([line]))));self.anchors.append(x['event'])
            assert self.anchors==['capture','received','bound'][:len(self.anchors)]
            assert int(x['source_ns'])==self.boot
            if x['event']=='bound':self.anchor=row_pose(x);self.anchor_state=ns(x['state_s']);self.anchor_sha=sha_line(line);self.anchor_observed=now
        lines=self.dt.read();now=time.monotonic_ns()
        for line in lines:
            if self.dh is None:self.dh=next(csv.reader([line]));assert self.dh[0]=='epoch';continue
            x=dict(zip(self.dh,next(csv.reader([line]))))
            if x['event']!='submit':continue
            t0=ns(x['epoch']);hits=[t for t in self.published if abs(t-t0)<=1000]
            assert len(hits)==1,(t0,hits)
            t,=hits;state=ns(x['process_state']);assert t<=state+1000 and self.published[t][2]<=now
            self.acks.append((t,state,now,sha_line(line)))
    def hf_seed(self,t,L,now):
        if self.anchor is None or self.anchor_state>t:return None,'anchor_unavailable'
        k=bisect_right(self.ht,t)-1
        if k<0:return None,'hf_unavailable'
        u=self.ht[k];H,line,received=self.hf[u]
        if not 0<=t-u<=MAX_HF_AGE_NS:return None,'hf_stale'
        j=bisect_right(self.lt,u)-1
        if j<0:return None,'lio_bracket_unavailable'
        lo=self.lt[j];hi=lo if lo==u else self.lt[j+1] if j+1<len(self.lt) else None
        if hi is None or hi>t or hi-lo>MAX_LIO_BRACKET_NS:return None,'lio_bracket_unavailable'
        L0,r0=self.lio[lo];L1,r1=self.lio[hi];Lu=interp(u,lo,hi,L0,L1)
        assert max(received,r0,r1,self.anchor_observed)<=now
        T=self.anchor@H@np.linalg.inv(Lu)@L
        return (T,dict(seed_kind='hf_causal',hf_epoch_ns=u,hf_pose=H.tolist(),hf_line_sha256=line,hf_observed_mono_ns=received,
            anchor_state_ns=self.anchor_state,anchor_sha256=self.anchor_sha,anchor_observed_mono_ns=self.anchor_observed,
            T_map_hf_world=self.anchor.tolist(),lio_lo_ns=lo,lio_hi_ns=hi,lio_lo=L0.tolist(),lio_hi=L1.tolist(),
            lio_lo_observed_ns=r0,lio_hi_observed_ns=r1,lio_at_hf=Lu.tolist())),None
    def select(self,t,L,now):
        self.update(now);now=time.monotonic_ns()
        eligible=[a for a in self.acks if a[0]<t and a[1]<=t and a[2]<=now]
        ack=eligible[-1] if eligible else None
        use_ack=self.mode=='ack-then-hf' and ack is not None and t-ack[0]<=ACK_ACTIVE_NS
        ans,why=(None,'ack_fresh') if use_ack else self.hf_seed(t,L,now)
        if ans is not None:T,meta=ans
        elif ack is not None:
            a,state,observed,line=ack;M,La,_=self.published[a];T=M@np.linalg.inv(La)@L
            meta=dict(seed_kind='ack_causal',ack_ns=a,ack_process_ns=state,ack_observed_mono_ns=observed,ack_line_sha256=line,
                ack_pose=M.tolist(),ack_lio=La.tolist(),fallback_reason=why)
        else:T=self.A@L;meta=dict(seed_kind='fixed_bootstrap',fallback_reason=why)
        assert np.isfinite(T).all()
        meta.update(seed_select_mono_ns=now,source_lio=L.tolist(),mode=self.mode,
            last_admitted_ns=None if ack is None else ack[0],admitted_age_ns=None if ack is None else t-ack[0])
        return T,meta
