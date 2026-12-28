#!/usr/bin/env python3
"""Build-only, reversible scheduling delta on the exact traced R2 source."""
import difflib,hashlib,json,sys,shutil
from pathlib import Path
H=Path(__file__).resolve().parent
def sha(b):return hashlib.sha256(b).hexdigest()
def patch(source,receipt,parent_receipt,evidence):
    original=source.read_bytes();before=json.loads(receipt.read_text())
    assert before==json.loads(parent_receipt.read_text()),'not exact traced R2 sources'
    assert sha(original)==before['source_files']['src/estimator.cpp']=='54884a387fecb50202ad57acec6463b5604d4e64cf151d1f78b55c96b6b103cf'
    s=original.decode()
    edits=[
      ('#include "startup_lio_gate.h"', '#include "startup_lio_gate.h"\n#include "future_lio_gate.h"'),
      ('    // Receipt is emitted by the actual C++ process', '''    if(futureLioEnabled()){
      future_lio_trace_.open(dir+"/future_lio_gate.csv");
      future_lio_trace_<<std::setprecision(17)<<"event,observation_t,state_t,witness_t,pending\\n";
      if(!future_lio_trace_)throw std::runtime_error("future LIO trace open failed");
    }
    // Receipt is emitted by the actual C++ process'''),
      ('      }else if(factor_delay_>0. && isGraphInited()){', '''      }else if(futureLioEnabled() && isGraphInited() &&
               unified_fusion::FutureLioGate::defer(ts,startup_gate_.state_t,!pending_lio_.empty())){
        pending_lio_.emplace_back(ts,T);
        if(pending_lio_.size()>200)throw std::runtime_error("future LIO queue overflow");
        traceFutureLio("enqueue",ts,-1.);
        drainLio();
      }else if(factor_delay_>0. && isGraphInited()){'''),
      ('    if(startup_gate_enabled_&&!startup_gate_.finished)\n      startup_gate_.observe', 
       '    if(startup_gate_enabled_&&(!startup_gate_.finished||futureLioEnabled()))\n      startup_gate_.observe'),
      ('  void drainLio(){', '''  bool futureLioEnabled() const {
    return startup_gate_enabled_ && compatibility_.transport==unified_fusion::Transport::LegacyBestEffort
           && factor_delay_==0.;
  }
  void traceFutureLio(const char* event,double t,double witness){
    future_lio_trace_<<event<<","<<t<<","<<startup_gate_.state_t<<","<<witness<<","<<pending_lio_.size()<<"\\n";
    if(!future_lio_trace_)throw std::runtime_error("future LIO trace failed");
  }
  void drainLio(){'''),
      ('    while(!pending_lio_.empty()&&!history_.empty()&&pending_lio_.front().first+factor_delay_<=history_.back().first){', '''    if(futureLioEnabled()){
      while(!pending_lio_.empty()){
        const auto& a=pending_lio_.front();
        const double w=unified_fusion::FutureLioGate::release(a.first,startup_gate_);
        if(w<0.)return;
        auto value=a;pending_lio_.pop_front();
        traceFutureLio("release",value.first,w);
        submitLio(value.first,value.second);
      }
      return;
    }
    while(!pending_lio_.empty()&&!history_.empty()&&pending_lio_.front().first+factor_delay_<=history_.back().first){'''),
      ('  std::ofstream startup_trace_;','  std::ofstream startup_trace_,future_lio_trace_;')
    ]
    for a,b in edits:
        assert s.count(a)==1,a
        s=s.replace(a,b,1)
    undo=s
    for a,b in reversed(edits):
        assert undo.count(b)==1,b
        undo=undo.replace(b,a,1)
    assert undo.encode()==original
    header=source.parent/'future_lio_gate.h';assert not header.exists()
    shutil.copyfile(H/'future_lio_gate.h',header)
    source.write_text(s)
    after=json.loads(receipt.read_text())
    after['source_files']['src/estimator.cpp']=sha(source.read_bytes())
    after['source_files']['src/future_lio_gate.h']=sha(header.read_bytes())
    receipt.write_text(json.dumps(after,indent=2)+'\n')
    evidence.mkdir(parents=True,exist_ok=True)
    (evidence/'future-source-receipt.json').write_text(json.dumps(dict(before=sha(original),after=sha(source.read_bytes()),header_sha256=sha(header.read_bytes()),reversible=True,scope='legacy zero-delay LIO only: defer future observations until state/key support without retiming or retry',promotion=False),indent=2)+'\n')
    (evidence/'future-lio.patch').write_text(''.join(difflib.unified_diff(original.decode().splitlines(True),s.splitlines(True),fromfile='estimator.cpp.r2',tofile='estimator.cpp.r4')))
if __name__=='__main__':patch(*map(Path,sys.argv[1:]))
