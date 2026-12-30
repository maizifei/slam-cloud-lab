"""Two independent ROS processes reserialize exact sampled Odometry messages.
Identify real byte offsets that differ, without replacing or normalizing tape."""
import hashlib,json,struct,sys
from pathlib import Path
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def pad_offsets(b):
    assert b[:4]==b'\0\1\0\0'
    i=12
    def advance(i):return i+4+struct.unpack_from('<I',b,i)[0]
    a=advance(i);k=a+(-(a-4))%4;c=advance(k);j=c+(-(c-4))%8
    # Odometry pose and twist have only fixed doubles after child_frame_id.
    assert len(b)-j==85*8,(len(b),j)
    return set(range(a,k))|set(range(c,j))
def sample(root,out):
    from rclpy.serialization import serialize_message,deserialize_message
    from nav_msgs.msg import Odometry
    from h_tape import p,LIO
    rs=[(t,b) for n,t,b in p.rows(root/'full/bag') if n==LIO][::64]
    result=[]
    for d,b in rs:
        a=deserialize_message(b,Odometry);s=serialize_message(a);assert deserialize_message(s,Odometry)==a and p.epoch(s)==p.epoch(b)
        result.append(dict(t=p.epoch(b),record_ns=d,original=b.hex(),serialized=s.hex(),semantic_equal=True))
    write(out,result)
def compare(a,b,out):
    A=read(a);B=read(b);assert len(A)==len(B)>0;counts={};outside=set();total=0;unknown=0
    for x,y in zip(A,B):
        assert x['original']==y['original'] and x['t']==y['t'] and x['record_ns']==y['record_ns'] and x['semantic_equal'] and y['semantic_equal']
        raw,u,v=map(bytes.fromhex,(x['original'],x['serialized'],y['serialized']))
        assert len(raw)==len(u)==len(v)
        offsets={i for i,(a,b,c) in enumerate(zip(raw,u,v)) if not a==b==c}
        if offsets:total+=1
        for i in offsets:counts[str(i)]=counts.get(str(i),0)+1
        try:outside|=offsets-pad_offsets(raw)
        except (AssertionError,struct.error):unknown+=1
    z=dict(stage='Map-4L-CDR-probe',samples=len(A),semantic_equal=True,different_byte_samples=total,different_offsets=counts,differences_outside_CDR_alignment_padding=sorted(outside),
        unknown_alignment_layout_samples=unknown,old_archived_CDR_missing=True,old_digest_cause_proven=False,new_shared_CDR_never_reserialized_for_replay=True)
    write(out,z);print(z)
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'sample':sample,'compare':compare}[mode](*map(Path,a))
