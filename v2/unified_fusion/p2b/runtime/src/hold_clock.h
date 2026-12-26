#pragma once
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>

namespace hold_clock {
// Experimental clock selection only. The default reproduces Run10.
struct Clock {
  enum class Mode { Legacy, RawEligible, RawEntryTrustedExit, DiagnosticTape };
  Mode mode=Mode::Legacy;
  double outage_s=.5;
  std::vector<double> intervals;
  void configure(const std::string& name, std::vector<double> tape) {
    if(name=="legacy") mode=Mode::Legacy;
    else if(name=="raw_eligible") mode=Mode::RawEligible;
    else if(name=="raw_entry_trusted_exit") mode=Mode::RawEntryTrustedExit;
    else if(name=="diagnostic_tape") mode=Mode::DiagnosticTape;
    else throw std::runtime_error("invalid hold clock mode");
    if(mode!=Mode::DiagnosticTape && !tape.empty()) throw std::runtime_error("tape requires diagnostic mode");
    if(mode==Mode::DiagnosticTape && (tape.empty()||tape.size()%2)) throw std::runtime_error("invalid Hold tape pairs");
    for(size_t i=0;i<tape.size();++i) if(!std::isfinite(tape[i])||tape[i]<=0.||(i&&tape[i]<=tape[i-1]))
      throw std::runtime_error("Hold tape timestamps must be positive and strictly increasing");
    intervals=std::move(tape);
  }
  bool outage(double t,double legacy,double raw,bool was_held=false) const {
    if(mode==Mode::DiagnosticTape) {
      for(size_t i=0;i<intervals.size();i+=2) if(t>=intervals[i]&&t<intervals[i+1]) return true;
      return false;
    }
    // Raw eligibility drives entry only; a raw Fixed return cannot release a held state.
    const bool use_raw=mode==Mode::RawEligible || (mode==Mode::RawEntryTrustedExit && !was_held);
    const double last=use_raw?raw:legacy;
    return last>0. && t-last>outage_s;
  }
};
inline bool selfTest() {
  Clock c;c.configure("legacy",{});
  if(c.outage(10.,9.5,8.)||!c.outage(10.,9.49,10.)) return false;
  c.configure("raw_eligible",{});
  if(c.outage(10.,8.,9.5)||!c.outage(10.,10.,9.4)) return false;
  c.configure("raw_entry_trusted_exit",{});
  if(c.outage(10.,8.,9.8,false)) return false; // raw eligible suppresses early entry
  if(!c.outage(10.,8.,9.4,false)) return false; // actual raw loss enters Hold
  if(!c.outage(11.,8.,10.9,true)) return false; // raw Fixed return is insufficient
  if(c.outage(11.,10.8,10.9,true)) return false; // trusted recovery releases
  if(!c.outage(12.,10.8,10.9,false)) return false; // next outage can enter again
  c.configure("diagnostic_tape",{10.,12.,20.,22.});
  if(c.outage(9.9,1.,1.)||!c.outage(10.,10.,10.)||c.outage(12.,1.,1.)||!c.outage(21.,21.,21.)) return false;
  try {c.configure("diagnostic_tape",{1.,2.,1.,3.});return false;} catch(const std::runtime_error&) {}
  Clock slow; slow.outage_s=1.5; slow.configure("legacy",{});
  if(slow.outage(10.,9.,9.) || !slow.outage(10.6,9.,9.)) return false;
  return true;
}
}
