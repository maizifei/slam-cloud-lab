#!/usr/bin/env python3
"""Reversible source-isolation patch against the exact frozen estimator."""
import difflib,hashlib,json,shutil,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sha=lambda v:hashlib.sha256(v).hexdigest()
def main(source,receipt,parent,evidence):
    source,receipt,parent,evidence=map(Path,(source,receipt,parent,evidence))
    p=json.loads(parent.read_text());r=json.loads(receipt.read_text())
    assert r==p and p==json.loads((H.parent/'P2_DEVELOPMENT_FREEZE.json').read_text())['source_receipt']
    original=source.read_bytes();assert sha(original)==p['source_files']['src/estimator.cpp']
    s=original.decode()
    changes=[
        ('#include "future_lio_gate.h"','#include "future_lio_gate.h"\n#include "absolute_source_contract.h"\n#include <rcl_interfaces/msg/parameter_descriptor.hpp>'),
        ('    auto t=std::make_shared<Transforms>();','    rcl_interfaces::msg::ParameterDescriptor source_flag_descriptor;\n    source_flag_descriptor.read_only=true;\n    source_flags_.gnss=declare_parameter("adapter.enable_gnss",true,source_flag_descriptor);\n    source_flags_.map=declare_parameter("adapter.enable_map",false,source_flag_descriptor);\n    source_flags_.requireExecutable();\n    auto t=std::make_shared<Transforms>();'),
        ('    gnss_sub_=create_subscription<Fix>','    if(source_flags_.gnss) gnss_sub_=create_subscription<Fix>'),
        ('    global_pub_=create_publisher<Odom>','    if(source_flags_.gnss) global_pub_=create_publisher<Odom>'),
        ('    if(locked_){\n      Pose G=', '    if(source_flags_.gnss&&locked_){\n      Pose G='),
        ('  ~Estimator() override {','  ~Estimator() override {\n    if(outdir_.empty())return;'),
        ('  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;','  unified_fusion::map1::SourceFlags source_flags_;\n  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;')]
    for a,b in changes:assert s.count(a)==1,a;s=s.replace(a,b,1)
    undo=s
    for a,b in reversed(changes):assert undo.count(b)==1;undo=undo.replace(b,a,1)
    assert undo.encode()==original
    header=source.parent/'absolute_source_contract.h';assert not header.exists()
    shutil.copyfile(H/header.name,header);source.write_text(s)
    r['source_files']['src/estimator.cpp']=sha(source.read_bytes());r['source_files']['src/'+header.name]=sha(header.read_bytes())
    receipt.write_text(json.dumps(r,indent=2)+'\n')
    (evidence/'map1a.patch').write_text(''.join(difflib.unified_diff(original.decode().splitlines(True),s.splitlines(True),fromfile='estimator.cpp.r4',tofile='estimator.cpp.map1a')))
    (evidence/'map1a-source-delta.json').write_text(json.dumps(dict(parent=sha(original),candidate=sha(source.read_bytes()),header=sha(header.read_bytes()),reversible=True,map_live=False,promotion=False),indent=2)+'\n')
if __name__=='__main__':main(*sys.argv[1:])
