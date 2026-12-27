#!/usr/bin/env python3
"""Restore historical PC2 receipt instrumentation, with one insertion only."""
import hashlib,json,re,sys
from pathlib import Path

def sha(s):return hashlib.sha256(s.encode()).hexdigest()
def patch(text):
    # Existing frozen startup patch instruments Livox and IMU. Copy precisely
    # the existing timestamp receipt (same file, same env, same fail-closed IO).
    m=list(re.finditer(r'void\s+ROSWrapper::stdMsgHandler\s*\(\s*const\s+sensor_msgs::msg::PointCloud2::SharedPtr\s+(\w+)\s*\)\s*\{',text))
    assert len(m)==1, 'expected exactly one PointCloud2 handler'
    a=text.index('static std::ofstream receipt',text.index('void ROSWrapper::livoxHandler'))
    b=text.index("<< '\\n';",a)+len("<< '\\n';")
    block=text[a:b];assert block.count('msg->header.stamp')==2
    assert 'lio_lidar_received_ns.txt' in block and 'HF_E2CR2R2_TRACE_DIR' in block
    assert 'R2R2 receipt trace failed' in block
    insert='\n      '+block.replace('msg->header.stamp',m[0].group(1)+'->header.stamp')+'\n'
    # Existing two lidar receipt occurrences are prohibited; avoid double patch.
    assert text.count('lio_lidar_received_ns.txt')==1
    pos=m[0].end();result=text[:pos]+insert+text[pos:]
    assert result[:pos]+result[pos+len(insert):]==text
    assert result.count('lio_lidar_received_ns.txt')==2
    return result,insert

if __name__=='__main__':
    p,out=map(Path,sys.argv[1:])
    old=p.read_text();new,insert=patch(old);p.write_text(new)
    out.write_text(json.dumps(dict(path=str(p),before_sha256=sha(old),after_sha256=sha(new),insertion_sha256=sha(insert),only_insertion=True,inserted=insert,scope='PointCloud2 reception timestamp receipt only; no estimation, QoS or gate changes'),indent=2)+'\n')
