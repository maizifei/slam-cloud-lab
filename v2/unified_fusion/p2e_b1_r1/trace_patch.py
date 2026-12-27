#!/usr/bin/env python3
"""Instrument the frozen estimator in scratch only; retain all original branch predicates."""
import hashlib,json,sys
from pathlib import Path
H=Path(__file__).resolve().parent
def sha(b):return hashlib.sha256(b).hexdigest()
def patch(source,receipt,parent_receipt,evidence):
    original=source.read_bytes()
    before=json.loads(receipt.read_text())
    assert before==json.loads(parent_receipt.read_text()),'staged sources differ from frozen PC2 parent'
    assert sha(original)==before['source_files']['src/estimator.cpp']=='ef5eb9b21728c74c8a6ce0cd16b439faecdadcd1cb1e9fde30fbbae9b3cd41bc'
    s=original.decode()
    pairs=[
      ('++gnss_admitted_;\n      last_raw_eligible_fix_', '++gnss_admitted_;\n      traceAdmission("admitted",ts);\n      last_raw_eligible_fix_'),
      ('    history_.push_back({ts,T});','    if(history_.empty()) traceAdmission("first_history",ts,ts,ts,ts);\n    history_.push_back({ts,T});'),
      ('      if(it==history_.end()||it==history_.begin())continue;', '      if(it==history_.end()||it==history_.begin()){\n        traceAdmission("no_bracket",g.t,history_.front().first,-1.,it==history_.end()?-1.:it->first);\n        continue;\n      }'),
      ('      if(g.t-a.first>max_dt_||b.first-g.t>max_dt_)continue;', '      if(g.t-a.first>max_dt_||b.first-g.t>max_dt_){\n        traceAdmission("bracket_gap",g.t,history_.front().first,a.first,b.first);\n        continue;\n      }'),
      ('      V3 w=P*antenna_; ++gnss_matched_;','      V3 w=P*antenna_; ++gnss_matched_;\n      traceAdmission("matched",g.t,history_.front().first,a.first,b.first);'),
      ('  void processFixes(){','''  void traceAdmission(const char* event,double t,double oldest=-1.,double lo=-1.,double hi=-1.){
    if(compatibility_.transport!=unified_fusion::Transport::LegacyBestEffort)return;
    if(!admission_trace_.is_open()){
      admission_trace_.open(outdir_+"/gnss_admission_lifecycle.csv");
      admission_trace_<<"event,epoch,oldest,lo,hi\\n"<<std::fixed<<std::setprecision(9);
    }
    admission_trace_<<event<<","<<t<<","<<oldest<<","<<lo<<","<<hi<<"\\n";
    admission_trace_.flush();
    if(!admission_trace_)throw std::runtime_error("GNSS admission lifecycle trace failed");
  }
  void processFixes(){'''),
      ('  std::deque<Pending> pending_;','  std::ofstream admission_trace_;\n  std::deque<Pending> pending_;'),
    ]
    for a,b in pairs:
        assert s.count(a)==1,a
        s=s.replace(a,b,1)
    reverse=s
    for a,b in reversed(pairs):
        assert reverse.count(b)==1,b
        reverse=reverse.replace(b,a,1)
    assert reverse.encode()==original
    source.write_text(s)
    after=json.loads(receipt.read_text())
    after['source_files']['src/estimator.cpp']=sha(source.read_bytes())
    receipt.write_text(json.dumps(after,indent=2)+'\n')
    evidence.mkdir(parents=True,exist_ok=True)
    (evidence/'parent-source-receipt.json').write_text(json.dumps(before,indent=2)+'\n')
    (evidence/'lifecycle-source-receipt.json').write_text(json.dumps(dict(before=sha(original),after=sha(source.read_bytes()),only_trace_insertions=True,reversible=True,scope='i2Nav admission lifecycle trace; no estimation, threshold, QoS or scheduling change',promotion=False),indent=2)+'\n')
    import difflib
    (evidence/'lifecycle.patch').write_text(''.join(difflib.unified_diff(original.decode().splitlines(True),s.splitlines(True),fromfile='estimator.cpp.before',tofile='estimator.cpp.after')))
if __name__=='__main__':patch(*map(Path,sys.argv[1:]))
